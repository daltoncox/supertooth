#include "receiver_controller.h"


#include <QByteArray>
#include <QDebug>
#include <QFile>
#include <QLoggingCategory>
#include <QMetaObject>
#include <QTimer>
#include <QVariantList>
#include <QVariantMap>

#include <cstring>

Q_LOGGING_CATEGORY(lcSession, "supertooth.session")

ReceiverController::ReceiverController(QObject *parent)
    : QObject(parent)
{
    m_session = backend_session_create();
    if (!m_session)
    {
        qCWarning(lcSession) << "Failed to create receiver session";
        emit errorOccurred(tr("Failed to create receiver session."));
    }
    else
    {
        qCInfo(lcSession) << "Receiver session created";
    }

    m_poll.setInterval(1000);   /* 1 Hz device-list poll */
    connect(&m_poll, &QTimer::timeout, this, &ReceiverController::pollDevices);
}

ReceiverController::~ReceiverController()
{
    stop();
    /* Join the worker rather than detaching it. A detached thread keeps
     * calling back into `this` (rowTrampoline -> handleRow, and the queued
     * onFinish) long after the controller is destroyed, which segfaulted on
     * app exit. stop() was just requested, so session_run()'s 50 ms stop
     * poll returns promptly; the blocking radio teardown runs on the worker
     * thread inside session_run(), so this join never blocks the GUI thread
     * for long. */
    if (m_thread && m_thread->joinable())
        m_thread->join();
    m_thread.reset();
    if (m_session)
        backend_session_destroy(m_session);
    m_session = nullptr;
    backend_device_snapshot_free(m_lastDevices);
    m_lastDevices = nullptr;
}

void ReceiverController::setRunning(bool running)
{
    if (m_running == running)
        return;
    m_running = running;
    emit runningChanged();
    emit canExportDevicesChanged();
}

bool ReceiverController::canExportDevices() const
{
    return m_running || backend_device_snapshot_count(m_lastDevices) > 0u;
}

void ReceiverController::setLastDevices(backend_device_snapshot_t *snap)
{
    backend_device_snapshot_free(m_lastDevices);
    m_lastDevices = snap;
    emit canExportDevicesChanged();
}

QString ReceiverController::exportDevices(const QUrl &file, const QString &format)
{
    const QString path = file.isLocalFile() ? file.toLocalFile() : file.toString();
    if (path.isEmpty())
        return tr("No file selected.");
    /* "csv", "json", or "txt-<field>" (one value per line). */
    const QString f = format.toLower();
    int backendFormat = BACKEND_EXPORT_CSV;
    if (f == QStringLiteral("json"))
        backendFormat = BACKEND_EXPORT_JSON;
    else if (f == QStringLiteral("txt-identifier"))
        backendFormat = BACKEND_EXPORT_TXT_IDENTIFIER;
    else if (f == QStringLiteral("txt-bdaddr"))
        backendFormat = BACKEND_EXPORT_TXT_BDADDR;
    else if (f == QStringLiteral("txt-lap"))
        backendFormat = BACKEND_EXPORT_TXT_LAP;
    else if (f == QStringLiteral("txt-adva"))
        backendFormat = BACKEND_EXPORT_TXT_ADVA;

    /* Running: this moment's list. Stopped: the list the session left. */
    backend_device_snapshot_t *fresh = nullptr;
    const backend_device_snapshot_t *snap = m_lastDevices;
    if (m_running && m_session)
    {
        fresh = backend_session_snapshot_devices(m_session);
        snap = fresh;
    }
    if (!snap)
        return tr("There are no devices to export yet.");

    char err[512] = {0};
    const QByteArray native = QFile::encodeName(path);
    const int rc = backend_device_snapshot_export(
        snap, native.constData(), backendFormat, err, sizeof(err));
    const size_t count = backend_device_snapshot_count(snap);
    backend_device_snapshot_free(fresh);
    if (rc != 0)
    {
        qCWarning(lcSession) << "device export failed:" << err;
        return tr("Export failed: %1").arg(QString::fromLocal8Bit(err));
    }
    qCInfo(lcSession) << "exported" << count << "devices to" << path;
    return QString();
}

void ReceiverController::setStarting(bool starting)
{
    if (m_starting == starting)
        return;
    m_starting = starting;
    emit startingChanged();
}

void ReceiverController::setStopping(bool stopping)
{
    if (m_stopping == stopping)
        return;
    m_stopping = stopping;
    emit stoppingChanged();
}

namespace {

/** Parsed start() configuration (see ReceiverController::start). */
struct RunConfig
{
    int inputType;
    QString deviceId;
    int sessionType;
    unsigned int channelCount;
    unsigned int bottomChannel;
    bool enableLe;
    bool enforceCrc;
    unsigned int acErrors;
    bool fullClockSolving;
    unsigned int lePhys;
    bool probeNames;
    bool probeExtended;
    bool probeDiscoverable;
    bool pageDiscoverable;
    int discoverInterval;
    int hciDev;
    QString hciAddr;
    backend_gain_t gain;
};

RunConfig parseRunConfig(const QVariantMap &c)
{
    RunConfig r;
    r.inputType = c.value("inputType", BACKEND_INPUT_HACKRF).toInt();
    r.deviceId = c.value("deviceId").toString();
    r.sessionType = c.value("sessionType", BACKEND_SESSION_HYBRID).toInt();
    r.channelCount = (unsigned int)qMax(1, c.value("channelCount", 1).toInt());
    r.bottomChannel = (unsigned int)qMax(0, c.value("bottomChannel", 0).toInt());
    r.enableLe = c.value("enableLe", true).toBool();
    r.enforceCrc = c.value("enforceCrc", true).toBool();
    r.acErrors = (unsigned int)qMax(0, c.value("acErrors", 0).toInt());
    r.fullClockSolving = c.value("fullClockSolving", true).toBool();
    r.lePhys = (unsigned int)c.value("lePhys", 0).toInt();
    r.probeNames = c.value("probeNames", false).toBool();
    r.probeExtended = c.value("probeExtended", false).toBool();
    r.probeDiscoverable = c.value("probeDiscoverable", false).toBool();
    r.pageDiscoverable = c.value("pageDiscoverable", false).toBool();
    r.discoverInterval =
        c.value("discoverInterval", BACKEND_DISCOVER_INTERVAL_DEFAULT_S).toInt();
    r.hciDev = qMax(0, c.value("hciDev", 0).toInt());
    r.hciAddr = c.value("hciAddr").toString();
    r.gain.hackrf_lna = c.value("hackrfLna", 24).toInt();
    r.gain.hackrf_vga = c.value("hackrfVga", 18).toInt();
    r.gain.hackrf_amp = c.value("hackrfAmp", false).toBool() ? 1 : 0;
    r.gain.bladerf_gain_db = c.value("bladerfGain", 30).toInt();
    int lna = 0, lpf = 0, dig = 0;
    backend_birria_default_gain(&lna, &lpf, &dig);
    r.gain.birria_lna = c.value("birriaLna", lna).toInt();
    r.gain.birria_lpf = c.value("birriaLpf", lpf).toInt();
    r.gain.birria_dig = c.value("birriaDig", dig).toInt();
    return r;
}

const char *sessionTypeName(int sessionType)
{
    switch (sessionType)
    {
    case BACKEND_SESSION_BLE:   return "ble";
    case BACKEND_SESSION_BREDR: return "bredr";
    default:                    return "hybrid";
    }
}

} // namespace

bool ReceiverController::start(const QVariantMap &config)
{
    const RunConfig cfg = parseRunConfig(config);

    qCInfo(lcSession).nospace().noquote()
        << "start() requested: mode=" << sessionTypeName(cfg.sessionType)
        << " inputType=" << cfg.inputType
        << " device=\"" << (cfg.deviceId.isEmpty() ? QString("<default>") : cfg.deviceId) << "\""
        << " channels=" << cfg.channelCount
        << " bottom=" << cfg.bottomChannel
        << " enableLe=" << cfg.enableLe
        << " enforceCrc=" << cfg.enforceCrc
        << " acErrors=" << cfg.acErrors
        << " fullClockSolving=" << cfg.fullClockSolving
        << " probeNames=" << cfg.probeNames
        << " probeExtended=" << cfg.probeExtended
        << " probeDiscoverable=" << cfg.probeDiscoverable
        << " pageDiscoverable=" << cfg.pageDiscoverable
        << " discoverInterval=" << cfg.discoverInterval << " hci=" << cfg.hciDev
        << " lna=" << cfg.gain.hackrf_lna
        << " vga=" << cfg.gain.hackrf_vga
        << " amp=" << cfg.gain.hackrf_amp
        << " bladerfGain=" << cfg.gain.bladerf_gain_db
        << " birriaGain=" << cfg.gain.birria_lna << ',' << cfg.gain.birria_lpf
        << ',' << cfg.gain.birria_dig
        << " running=" << m_running;

    if (m_running)
    {
        qCWarning(lcSession) << "start() ignored: already running";
        return true;
    }

    if (!m_session)
    {
        /* A previous run's onFinish() cleanup thread releases the old session;
         * recreate a fresh one for this run. */
        m_session = backend_session_create();
        if (!m_session)
        {
            qCWarning(lcSession) << "start() aborted: no session";
            emit errorOccurred(tr("No receiver session available."));
            return false;
        }
    }

    if (cfg.inputType == BACKEND_INPUT_FILE)
    {
        qCWarning(lcSession) << "start() aborted: file replay not supported";
        emit errorOccurred(tr("File replay is not yet supported."));
        return false;
    }

    if (cfg.deviceId.isEmpty() &&
        backend_get_default_device(nullptr, 0u, nullptr, 0u) != 0)
    {
        qCWarning(lcSession) << "start() aborted: no devices found";
        emit errorOccurred(tr("No devices found."));
        emit deviceFailed(tr("No devices found."));
        return false;
    }

    if ((cfg.probeNames || cfg.probeExtended || cfg.probeDiscoverable) &&
        backend_input_owns_hci(cfg.inputType, cfg.deviceId.toUtf8().constData(),
                               cfg.hciDev))
    {
        const QString msg =
            tr("hci%1 is this receiver's own Bluetooth controller, which the "
               "session takes over. Pick another adapter for Active Info "
               "Collection.").arg(cfg.hciDev);
        qCWarning(lcSession) << "start() aborted:" << msg;
        emit errorOccurred(msg);
        return false;
    }

    backend_session_set_ac_errors(m_session, cfg.acErrors);
    backend_session_set_full_clock_solving(m_session, cfg.fullClockSolving ? 1 : 0);
    backend_session_set_le_phys(m_session, cfg.lePhys);
    backend_session_set_active_info(m_session, cfg.probeNames ? 1 : 0,
                                    cfg.probeExtended ? 1 : 0,
                                    cfg.probeDiscoverable ? 1 : 0,
                                    cfg.pageDiscoverable ? 1 : 0,
                                    cfg.discoverInterval,
                                    cfg.hciDev, cfg.hciAddr.toUtf8().constData());
    backend_session_set_status_cb(m_session, &statusTrampoline, this);
    backend_session_set_started_cb(m_session, &startedTrampoline, this);

    /* A prior run's worker is always joined and released by onFinish() before
     * running() flips back to false, so nothing should be pending here. Guard
     * defensively: if a thread is somehow still joinable, session_run() has
     * already returned (otherwise running() would be true and start() would
     * have bailed), so this join is immediate. */
    if (m_thread && m_thread->joinable())
        m_thread->join();
    m_thread.reset();

    backend_session_t *session = m_session;
    ReceiverController *self = this;

    /* No stopped-callback is registered: running() stays true until
     * onFinish() runs (queued only after session_run() has torn the radio
     * down), so a new start() can never race a still-finishing worker. */
    m_thread = std::make_unique<std::thread>([session, cfg, self]() {
        const QByteArray idBytes = cfg.deviceId.toUtf8();
        const char *idPtr = idBytes.isEmpty() ? nullptr : idBytes.constData();
        int result;

        qCInfo(lcSession) << "worker: running" << sessionTypeName(cfg.sessionType)
                          << "session";
        if (cfg.sessionType == BACKEND_SESSION_BLE)
            result = backend_session_run_ble(session, cfg.bottomChannel,
                                             cfg.channelCount, cfg.inputType,
                                             idPtr, cfg.enforceCrc ? 1 : 0,
                                             &cfg.gain, &rowTrampoline, self);
        else if (cfg.sessionType == BACKEND_SESSION_BREDR)
            result = backend_session_run_bredr(session, cfg.channelCount,
                                               cfg.bottomChannel, cfg.inputType,
                                               idPtr, &cfg.gain,
                                               &rowTrampoline, self);
        else
            result = backend_session_run_hybrid(session, cfg.channelCount,
                                                cfg.bottomChannel,
                                                cfg.enableLe ? 1 : 0,
                                                cfg.inputType, idPtr,
                                                cfg.enforceCrc ? 1 : 0,
                                                &cfg.gain, &rowTrampoline, self);
        qCInfo(lcSession) << "worker: session returned" << result;
        QMetaObject::invokeMethod(self, [self, result]() {
            self->onFinish(result);
        }, Qt::QueuedConnection);
    });

    setLastDevices(nullptr);
    setStarting(true);
    setRunning(true);
    m_poll.start();
    return true;
}

void ReceiverController::stop()
{
    qCInfo(lcSession) << "stop() requested; running=" << m_running;
    if (m_session)
        backend_session_request_stop(m_session);
    if (m_running)
    {
        setStarting(false);
        setStopping(true);
    }
    /* The worker observes the stop request within its 50 ms poll, tears the
     * radio down inside session_run(), then posts onFinish(); running() stays
     * true until that queued onFinish() runs on the main thread. */
}

void ReceiverController::onFinish(int result)
{
    qCInfo(lcSession) << "onFinish: result=" << result;

    m_poll.stop();

    /* Capture the session/thread handles we own so a subsequent start() that
     * reassigns m_session/m_thread cannot be destroyed by this cleanup. */
    backend_session_t *old_session = m_session;
    std::unique_ptr<std::thread> old_thread = std::move(m_thread);
    m_session = nullptr;
    m_thread.reset();

    /* The worker has already returned from backend_session_run_*(), which
     * performed the blocking radio teardown on its own thread before posting
     * this callback. Joining is therefore immediate, and doing it here on the
     * main thread keeps `this` alive until every worker callback has drained —
     * no detached cleanup thread, so nothing outlives the controller. */
    if (old_thread && old_thread->joinable())
        old_thread->join();
    /* The device table keeps showing this session's rows after the stop:
     * keep them for File > Export before the registries are freed. */
    if (old_session)
    {
        setLastDevices(backend_session_snapshot_devices(old_session));
        backend_session_destroy(old_session);
    }

    setStarting(false);
    setStopping(false);
    setRunning(false);
    if (result != 0)
    {
        qCWarning(lcSession) << "receiver failed with code" << result;
        /* A run fails when the radio cannot open/configure/start (the window
         * is already validated by the GUI), or when a live radio's stream
         * ends by itself mid-run; a requested stop returns 0. */
        char why[256];
        backend_last_radio_error(why, sizeof(why));
        const QString msg = why[0]
            ? tr("Receiver failed: %1").arg(QString::fromUtf8(why))
            : tr("Device failed to open (code %1).").arg(result);
        emit errorOccurred(msg);
        emit deviceFailed(msg);
    }
    else
    {
        qCInfo(lcSession) << "receiver session stopped cleanly";
    }
}

/* static */ void ReceiverController::startedTrampoline(void *user)
{
    auto *self = static_cast<ReceiverController *>(user);
    if (!self)
        return;
    /* Worker thread: hop to the main thread. Queued like onFinish(), so it
     * runs before it, and a stop requested meanwhile has already cleared
     * starting (setStarting(false) is then a no-op). */
    QMetaObject::invokeMethod(self, [self]() {
        if (!self->m_stopping)
            self->setStarting(false);
    }, Qt::QueuedConnection);
}

/* static */ void ReceiverController::statusTrampoline(int ok, const char *message,
                                                       void *user)
{
    auto *self = static_cast<ReceiverController *>(user);
    if (!self)
        return;
    const QString msg = QString::fromUtf8(message ? message : "");
    if (ok == 1)
        qCInfo(lcSession).noquote() << "probing:" << msg;
    else if (ok == 2)
        qCWarning(lcSession).noquote() << "extended info unavailable, names only:" << msg;
    else
        qCWarning(lcSession).noquote() << "probing unavailable:" << msg;
    /* Called on the worker thread: the signal is queued to QML. */
    emit self->activeInfoStatus(ok == 1, ok == 2, msg);
}

QVariantList ReceiverController::hciAdapters() const
{
    backend_hci_adapter_t ads[16];
    const size_t n = backend_list_hci_adapters(ads, 16u);
    QVariantList out;
    for (size_t i = 0u; i < n; i++)
    {
        QVariantMap m;
        m.insert(QStringLiteral("devId"), ads[i].dev_id);
        m.insert(QStringLiteral("name"), QString::fromUtf8(ads[i].name));
        m.insert(QStringLiteral("addr"), QString::fromUtf8(ads[i].addr));
        m.insert(QStringLiteral("up"), ads[i].up != 0);
        m.insert(QStringLiteral("label"),
                 QStringLiteral("%1 (%2)%3")
                     .arg(QString::fromUtf8(ads[i].name), QString::fromUtf8(ads[i].addr),
                          ads[i].up ? QString() : QStringLiteral(" - down")));
        out.append(m);
    }
    return out;
}

bool ReceiverController::inputOwnsHci(int inputType, const QString &deviceId,
                                      int hciDev) const
{
    if (deviceId.isEmpty())
        return false;
    return backend_input_owns_hci(inputType, deviceId.toUtf8().constData(),
                                  hciDev) != 0;
}

/* static */ void ReceiverController::rowTrampoline(const backend_row_t *row,
                                                    void *user)
{
    auto *self = static_cast<ReceiverController *>(user);
    if (self)
        self->handleRow(row);
}

void ReceiverController::handleRow(const backend_row_t *row)
{
    QVariantMap map;
    map.insert(QStringLiteral("no"),    QVariant::fromValue(row->no));
    map.insert(QStringLiteral("time"),  QString::fromUtf8(row->time));
    map.insert(QStringLiteral("rssiDb"), QVariant::fromValue(row->rssi_db));
    map.insert(QStringLiteral("proto"), QString::fromUtf8(row->proto));
    map.insert(QStringLiteral("chIdx"), QVariant::fromValue(row->ch_idx));
    map.insert(QStringLiteral("addr"),  QString::fromUtf8(row->addr));
    map.insert(QStringLiteral("src"),   QString::fromUtf8(row->src));
    map.insert(QStringLiteral("dst"),   QString::fromUtf8(row->dst));
    map.insert(QStringLiteral("type"),  QString::fromUtf8(row->type));
    map.insert(QStringLiteral("addrType"), QString::fromUtf8(row->addr_type));
    map.insert(QStringLiteral("info"),  QString::fromUtf8(row->info));

    QByteArray raw(reinterpret_cast<const char *>(row->raw),
                   (int)row->raw_len);
    map.insert(QStringLiteral("rawBytes"), raw);

    QVariantList detail;
    detail.reserve((int)row->detail_count);
    for (unsigned int i = 0u; i < row->detail_count; i++)
    {
        QVariantMap pair;
        pair.insert(QStringLiteral("field"),
                    QString::fromUtf8(row->detail_keys[i]));
        pair.insert(QStringLiteral("value"),
                    QString::fromUtf8(row->detail_vals[i]));
        pair.insert(QStringLiteral("section"),
                    QString::fromUtf8(row->detail_sects[i]));
        detail.append(pair);
    }
    map.insert(QStringLiteral("detail"), detail);

    emit frameDecoded(map);
}

void ReceiverController::pollDevices()
{
    if (!m_session || !m_running)
        return;

    /* The promoted BLE registry can now hold 512 connections; combined
     * with the other device/connection registries the total entity count
     * can exceed the old 256 buffer, so allocate on the heap to avoid
     * truncation. */
    const size_t cap = 4096u;
    backend_entity_t *buf = (backend_entity_t *)calloc(cap, sizeof(backend_entity_t));
    if (!buf)
        return;
    size_t count = backend_session_poll_entities(m_session, buf, cap);
    if (count == 0u)
    {
        emit devicesUpdated(QVariantList());
        free(buf);
        return;
    }

    QVariantList list;
    list.reserve((int)count);
    for (size_t i = 0u; i < count; i++)
    {
        const backend_entity_t *e = &buf[i];
        QVariantMap m;
        m.insert(QStringLiteral("id"), (qint64)e->id);
        m.insert(QStringLiteral("kind"), e->kind);
        m.insert(QStringLiteral("inquiry"), e->inquiry != 0);
        m.insert(QStringLiteral("discoverable"), e->discoverable != 0);
        m.insert(QStringLiteral("proto"), QString::fromUtf8(e->proto));
        m.insert(QStringLiteral("device"), QString::fromUtf8(e->device));
        m.insert(QStringLiteral("addr"), QString::fromUtf8(e->addr));
        m.insert(QStringLiteral("bdaddr"), QString::fromUtf8(e->bdaddr));
        m.insert(QStringLiteral("oui"), QString::fromUtf8(e->oui));
        m.insert(QStringLiteral("addrType"), QString::fromUtf8(e->addr_type));
        m.insert(QStringLiteral("displayName"), QString::fromUtf8(e->name));
        m.insert(QStringLiteral("manufacturer"), QString::fromUtf8(e->manufacturer));
        m.insert(QStringLiteral("services"), QString::fromUtf8(e->services));
        m.insert(QStringLiteral("appearance"), QString::fromUtf8(e->appearance));
        m.insert(QStringLiteral("flags"), QString::fromUtf8(e->flags));
        m.insert(QStringLiteral("deviceClass"), QString::fromUtf8(e->device_class));
        m.insert(QStringLiteral("codMajor"), QString::fromUtf8(e->cod_major));
        m.insert(QStringLiteral("codMinor"), QString::fromUtf8(e->cod_minor));
        m.insert(QStringLiteral("codServices"), QString::fromUtf8(e->cod_services));
        m.insert(QStringLiteral("txPower"), e->tx_power_valid ? QVariant::fromValue((int)e->tx_power) : QVariant());
        m.insert(QStringLiteral("rssiDb"), (double)e->rssi_db);
        m.insert(QStringLiteral("rssiValid"), e->rssi_valid ? true : false);
        m.insert(QStringLiteral("firstSeenMs"), (qlonglong)e->first_seen_ms);
        m.insert(QStringLiteral("lastSeenMs"), (qlonglong)e->last_seen_ms);
        m.insert(QStringLiteral("packetsSeen"), (qulonglong)e->total_packets);
        m.insert(QStringLiteral("packetRate"), (int)e->packet_rate);
        m.insert(QStringLiteral("crcInit"), (qulonglong)e->crc_init);
        m.insert(QStringLiteral("crcInitConfirmed"), e->crc_init_confirmed ? true : false);
        m.insert(QStringLiteral("crcInitCandidates"), (int)e->crc_init_candidates);
        m.insert(QStringLiteral("groupId"), (qulonglong)e->group_id);
        m.insert(QStringLiteral("ltSlot"), (int)e->lt_slot);
        m.insert(QStringLiteral("bredrClock"), QString::fromUtf8(e->bredr_clock));
        m.insert(QStringLiteral("bredrClockValid"), e->bredr_clock_valid ? true : false);
        m.insert(QStringLiteral("bredrUapFromHop"), e->bredr_uap_from_hop ? true : false);
        m.insert(QStringLiteral("afhMap"), QString::fromUtf8(e->afh_map));
        m.insert(QStringLiteral("afhUsed"), (int)e->afh_used);
        m.insert(QStringLiteral("afhUnused"), (int)e->afh_unused);
        m.insert(QStringLiteral("phyMix"), QString::fromUtf8(e->phy_mix));
        m.insert(QStringLiteral("escoState"), e->esco_state);
        m.insert(QStringLiteral("escoInterval"), (int)e->esco_interval_slots);
        if (e->pkt_type_count > 0u)
        {
            QVariantList types;
            for (unsigned int t = 0; t < e->pkt_type_count; t++)
            {
                QVariantMap pt;
                pt.insert(QStringLiteral("name"), QString::fromUtf8(e->pkt_types[t].name));
                pt.insert(QStringLiteral("fromCentral"), (qulonglong)e->pkt_types[t].from_central);
                pt.insert(QStringLiteral("toCentral"), (qulonglong)e->pkt_types[t].to_central);
                pt.insert(QStringLiteral("undirected"), (qulonglong)e->pkt_types[t].undirected);
                types.append(pt);
            }
            m.insert(QStringLiteral("pktTypes"), types);
        }
        if (e->active_state != 0)
        {
            m.insert(QStringLiteral("activeStatus"), QString::fromUtf8(e->active_status));
            m.insert(QStringLiteral("lmpVersion"), QString::fromUtf8(e->lmp_version));
            QVariantList pages;
            for (int p = 0; p < 3; p++)
            {
                if (!(e->lmp_pages_valid & (1 << p)))
                    continue;
                char names[1024];
                backend_lmp_features_text(p, e->lmp_features[p], names, sizeof(names));
                QString hex;
                for (int b = 0; b < 8; b++)
                    hex += QStringLiteral("%1%2").arg(b ? " " : "")
                               .arg(e->lmp_features[p][b], 2, 16, QChar('0'));
                QVariantMap page;
                page.insert(QStringLiteral("page"), p);
                page.insert(QStringLiteral("hex"), hex);
                page.insert(QStringLiteral("names"), QString::fromUtf8(names));
                pages.append(page);
            }
            m.insert(QStringLiteral("lmpFeatures"), pages);
        }
        list.append(m);
    }
    emit devicesUpdated(list);
    free(buf);
}
