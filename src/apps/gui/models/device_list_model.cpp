#include "device_list_model.h"

#include <QDateTime>
#include <QStringList>
#include <QVariant>
#include <QVariantMap>

#include <algorithm>

DeviceListModel::DeviceListModel(QObject *parent)
    : QAbstractListModel(parent)
{
}

int DeviceListModel::rowCount(const QModelIndex &parent) const
{
    if (parent.isValid())
        return 0;
    return m_rows.size();
}

QHash<int, QByteArray> DeviceListModel::roleNames() const
{
    return {
        {RssiRole,        "rssi"},
        {ProtoRole,       "proto"},
        {TypeRole,        "type"},
        {AddrRole,        "addr"},
        {DeviceRole,      "device"},
        {IdentifierRole,  "identifier"},
        {FirstSeenRole,   "firstSeen"},
        {LastSeenRole,    "lastSeen"},
        {PacketsSeenRole, "packetsSeen"},
        {PacketRateRole,  "packetRate"},
        {DeviceIdRole,    "deviceId"},
        {DiscoverableRole, "discoverable"},
        {AddressRole,     "address"},
        {VendorRole,      "vendor"},
        {DisplayNameRole, "displayName"},
        {ManufacturerRole, "manufacturer"},
        {ServicesRole,    "services"},
        {AddrTypeRole,    "addrType"},
        {TxPowerRole,     "txPower"},
        {DeviceClassRole, "deviceClass"},
        {CrcInitRole,     "crcInit"},
        {ClockRole,       "clock"},
        {PhyMixRole,      "phyMix"},
        {LmpVersionRole,  "lmpVersion"},
    };
}

QVariant DeviceListModel::data(const QModelIndex &index, int role) const
{
    if (!index.isValid() || index.row() < 0 || index.row() >= m_rows.size())
        return {};
    const Row &r = m_rows.at(index.row());
    switch (role)
    {
    case RssiRole:
        return QVariant::fromValue(r.rssiValid
                                       ? r.rssiDb
                                       : kRssiSentinel);
    case ProtoRole:       return r.proto;
    case TypeRole:        return typeLabelFor(r);
    case AddrRole:        return r.addr;
    case DeviceRole:      return r.device;
    case IdentifierRole:  return identifierLabelFor(r);
    case LastSeenRole:
        return r.lastSeenMs == 0
                   ? QVariant()
                   : QVariant::fromValue(
                         QDateTime::fromMSecsSinceEpoch(r.lastSeenMs));
    case FirstSeenRole:
        return r.firstSeenMs == 0
                   ? QVariant()
                   : QVariant::fromValue(
                         QDateTime::fromMSecsSinceEpoch(r.firstSeenMs));
    case PacketsSeenRole: return QVariant::fromValue(r.packetsSeen);
    case PacketRateRole:  return QVariant::fromValue(r.lastRate);
    case DeviceIdRole:    return r.id;
    case DiscoverableRole:
        return r.discoverable != 0 && r.node.kind == BACKEND_KIND_BREDR_DEVICE &&
               r.node.lt_slot == BACKEND_LT_SLOT_CENTRAL;
    default:
        break;
    }
    if (role >= AddressRole && role <= LmpVersionRole)
        return optionalText(r, QString::fromUtf8(roleNames().value(role)));
    return {};
}

QString DeviceListModel::optionalText(const Row &r, const QString &n)
{
    const auto known = [](const QString &v) {
        return (v == QStringLiteral("--")) ? QString() : v;
    };
    if (n == QStringLiteral("address"))
        return !r.bdaddr.isEmpty() ? r.bdaddr : r.addr;
    if (n == QStringLiteral("vendor"))       return r.oui;
    if (n == QStringLiteral("displayName"))  return r.displayName;
    if (n == QStringLiteral("manufacturer")) return r.manufacturer;
    if (n == QStringLiteral("services"))     return r.services;
    if (n == QStringLiteral("addrType"))     return r.addrType;
    if (n == QStringLiteral("txPower"))
        return r.txPowerValid ? QString::number(r.txPower) + QStringLiteral(" dBm")
                              : QString();
    if (n == QStringLiteral("deviceClass"))  return r.deviceClass;
    if (n == QStringLiteral("crcInit"))
        return (r.proto == QStringLiteral("LE") &&
                r.device == QStringLiteral("connection") && r.crcInitConfirmed)
                   ? QStringLiteral("0x") +
                         QStringLiteral("%1").arg(r.crcInit, 6, 16, QChar('0')).toUpper()
                   : QString();
    if (n == QStringLiteral("clock"))        return known(r.bredrClock);
    if (n == QStringLiteral("phyMix"))       return known(r.phyMix);
    if (n == QStringLiteral("lmpVersion"))   return r.lmpVersion;
    return {};
}

DeviceListModel::Row DeviceListModel::parseRow(const QVariantMap &m)
{
    Row r;
    r.id = m.value(QStringLiteral("id")).toLongLong();
    r.proto = m.value(QStringLiteral("proto")).toString();
    r.device = m.value(QStringLiteral("device")).toString();
    r.addr = m.value(QStringLiteral("addr")).toString();
    r.bdaddr = m.value(QStringLiteral("bdaddr")).toString();
    r.oui = m.value(QStringLiteral("oui")).toString();
    r.addrType = m.value(QStringLiteral("addrType")).toString();
    r.displayName = m.value(QStringLiteral("displayName")).toString();
    r.manufacturer = m.value(QStringLiteral("manufacturer")).toString();
    r.services = m.value(QStringLiteral("services")).toString();
    r.appearance = m.value(QStringLiteral("appearance")).toString();
    r.flags = m.value(QStringLiteral("flags")).toString();
    r.deviceClass = m.value(QStringLiteral("deviceClass")).toString();
    r.codMajor = m.value(QStringLiteral("codMajor")).toString();
    r.codMinor = m.value(QStringLiteral("codMinor")).toString();
    r.codServices = m.value(QStringLiteral("codServices")).toString();
    const QVariant txp = m.value(QStringLiteral("txPower"));
    r.txPowerValid = txp.isValid() ? 1 : 0;
    r.txPower = txp.isValid() ? txp.toInt() : 0;
    r.rssiValid = m.value(QStringLiteral("rssiValid")).toBool() ? 1 : 0;
    r.rssiDb = r.rssiValid ? m.value(QStringLiteral("rssiDb")).toDouble()
                           : qQNaN();
    r.firstSeenMs = m.value(QStringLiteral("firstSeenMs")).toLongLong();
    r.lastSeenMs = m.value(QStringLiteral("lastSeenMs")).toLongLong();
    r.firstFrameMs = r.firstSeenMs;
    r.packetsSeen = m.value(QStringLiteral("packetsSeen")).toULongLong();
    r.lastRate = m.value(QStringLiteral("packetRate")).toInt();
    r.crcInit = (uint32_t)m.value(QStringLiteral("crcInit")).toUInt();
    r.crcInitConfirmed =
        m.value(QStringLiteral("crcInitConfirmed")).toBool() ? 1 : 0;
    r.crcInitCandidates = m.value(QStringLiteral("crcInitCandidates")).toInt();
    r.bredrClock = m.value(QStringLiteral("bredrClock")).toString();
    r.bredrClockValid = m.value(QStringLiteral("bredrClockValid")).toBool() ? 1 : 0;
    r.bredrUapFromHop = m.value(QStringLiteral("bredrUapFromHop")).toBool() ? 1 : 0;
    r.afhMap = m.value(QStringLiteral("afhMap")).toString();
    r.afhUsed = m.value(QStringLiteral("afhUsed")).toInt();
    r.afhUnused = m.value(QStringLiteral("afhUnused")).toInt();
    r.phyMix = m.value(QStringLiteral("phyMix")).toString();
    r.pktTypes = m.value(QStringLiteral("pktTypes")).toList();
    r.escoState = m.value(QStringLiteral("escoState")).toInt();
    r.escoInterval = m.value(QStringLiteral("escoInterval")).toInt();
    r.discoverable = m.value(QStringLiteral("discoverable")).toBool() ? 1 : 0;
    r.activeStatus = m.value(QStringLiteral("activeStatus")).toString();
    r.lmpVersion = m.value(QStringLiteral("lmpVersion")).toString();
    r.lmpFeatures = m.value(QStringLiteral("lmpFeatures")).toList();
    r.node.kind = m.value(QStringLiteral("kind")).toInt();
    r.node.id = (uint64_t)r.id;
    r.node.group_id = m.value(QStringLiteral("groupId")).toULongLong();
    r.node.lt_slot = m.value(QStringLiteral("ltSlot"), -1).toInt();
    r.node.inquiry = m.value(QStringLiteral("inquiry")).toBool() ? 1 : 0;
    r.node.esco = r.escoState == BACKEND_ESCO_YES ? 1 : 0;
    return r;
}

QVector<DeviceListModel::Row> DeviceListModel::buildRows(const QVariantList &rows)
{
    /* Rows are rebuilt from scratch each poll: carry each entity's RSSI
     * history forward by stable id. */
    QHash<qint64, QVector<QPointF>> oldSeries;
    for (const Row &r : m_all)
        oldSeries.insert(r.id, r.avgSeries);
    const qint64 now = QDateTime::currentMSecsSinceEpoch();

    QVector<Row> next;
    next.reserve(rows.size());
    for (const QVariant &v : rows)
    {
        Row r = parseRow(v.toMap());

        r.avgSeries = oldSeries.value(r.id);
        if (r.rssiValid)
        {
            const double x = (now - r.firstFrameMs) / 1000.0;
            r.avgSeries.append(QPointF(x, r.rssiDb));
            if (r.avgSeries.size() > kMaxSeriesPoints)
                r.avgSeries.removeFirst();
        }
        next.append(r);
    }

    /* Keep the active column sort stable across polls: re-sort the incoming
     * rows the same way the previous snapshot was sorted, so a user-initiated
     * sort doesn't make every later poll look "structural" (which would force
     * a full reset again). */
    if (!m_sortRoleName.isEmpty() && next.size() >= 2)
        std::stable_sort(next.begin(), next.end(),
                         [this](const Row &a, const Row &b) { return lessThan(a, b); });
    return next;
}

void DeviceListModel::emitAllRowsChanged()
{
    if (m_rows.isEmpty())
        return;
    emit dataChanged(index(0, 0), index(m_rows.size() - 1, 0),
                     {RssiRole, ProtoRole, TypeRole, AddrRole, DeviceRole,
                      IdentifierRole, FirstSeenRole, LastSeenRole,
                      PacketsSeenRole, PacketRateRole, DeviceIdRole,
                      DiscoverableRole, AddressRole, VendorRole,
                      DisplayNameRole, ManufacturerRole, ServicesRole,
                      AddrTypeRole, TxPowerRole, DeviceClassRole, CrcInitRole,
                      ClockRole, PhyMixRole, LmpVersionRole});
}

bool DeviceListModel::hasSameIds(const QVector<Row> &next) const
{
    if (next.size() != m_rows.size())
        return false;
    QSet<qint64> curIds;
    curIds.reserve(m_rows.size());
    for (const Row &r : m_rows)
        curIds.insert(r.id);
    for (const Row &r : next)
        if (!curIds.contains(r.id))
            return false;
    return true;
}

void DeviceListModel::applySameIds(const QVector<Row> &next)
{
    bool sameOrder = true;
    for (int i = 0; sameOrder && i < next.size(); ++i)
        sameOrder = next.at(i).id == m_rows.at(i).id;

    m_rows = next;
    rebuildLookup();
    if (sameOrder)
    {
        emitAllRowsChanged();
    }
    else
    {
        emit layoutAboutToBeChanged();
        emit layoutChanged();
    }
}

void DeviceListModel::applyMembershipChange(const QVector<Row> &next)
{
    const int oldSize = m_rows.size();

    QSet<qint64> newIds;
    newIds.reserve(next.size());
    for (const Row &r : next)
        newIds.insert(r.id);

    // Step 1: precise removals, descending so indexes stay valid.
    for (int i = m_rows.size() - 1; i >= 0; --i)
    {
        if (!newIds.contains(m_rows.at(i).id))
        {
            beginRemoveRows(QModelIndex(), i, i);
            m_rows.removeAt(i);
            endRemoveRows();
        }
    }
    rebuildLookup();

    // Step 2: refresh survivor payloads in place (by stable id).
    QHash<qint64, Row> freshById;
    freshById.reserve(next.size());
    for (const Row &r : next)
        freshById.insert(r.id, r);
    for (Row &row : m_rows)
    {
        auto it = freshById.find(row.id);
        if (it != freshById.end())
            row = it.value();
    }

    // Step 3: do survivors sit in final relative order already? Walk `next`,
    // skipping new arrivals; the rest must match m_rows exactly for pure
    // inserts to be valid.
    bool survivorsOrdered = true;
    int cur = 0;
    for (const Row &r : next)
    {
        if (!m_rowById.contains(r.id))
            continue; // new arrival, handled by the insert below
        if (cur >= m_rows.size() || m_rows.at(cur).id != r.id)
        {
            survivorsOrdered = false;
            break;
        }
        ++cur;
    }
    if (cur != m_rows.size())
        survivorsOrdered = false;

    if (survivorsOrdered)
    {
        // Step 4a: pure inserts at final sorted positions.
        int pos = 0;
        for (const Row &r : next)
        {
            if (pos < m_rows.size() && m_rows.at(pos).id == r.id)
            {
                ++pos;
                continue;
            }
            beginInsertRows(QModelIndex(), pos, pos);
            m_rows.insert(pos, r);
            endInsertRows();
            ++pos;
        }
        rebuildLookup();
        emitAllRowsChanged();
    }
    else
    {
        // Step 4b: survivors reordered as well: assign the pre-sorted `next`
        // wholesale and reuse delegates via layoutChanged (still no reset,
        // so no delegate destruction).
        m_rows = next;
        rebuildLookup();
        emit layoutAboutToBeChanged();
        emit layoutChanged();
    }

    if (m_rows.size() != oldSize)
        emit countChanged();
}

void DeviceListModel::setRows(const QVariantList &rows)
{
    const int oldTotal = m_all.size();
    m_all = buildRows(rows);
    if (m_all.size() != oldTotal)
        emit totalCountChanged();
    if (!m_paused)
        publish();
}

void DeviceListModel::publish()
{
    const QVector<Row> next = visibleRows(m_paused ? m_pausedAll : m_all);

    /* Emit the lightest signal that is correct:
     *   - same ids, same order  -> dataChanged    (delegates untouched)
     *   - same ids, new order   -> layoutChanged  (delegates reused, reordered)
     *   - ids added/removed     -> incremental insert/remove
     * beginResetModel()/endResetModel() must be avoided for the common
     * data-refresh case: it destroys and recreates every delegate on the GUI
     * thread every poll and starves input handling during a live capture. */
    if (hasSameIds(next))
        applySameIds(next);
    else
        applyMembershipChange(next);
}

void DeviceListModel::clear()
{
    // A new capture starts live.
    if (m_paused)
    {
        m_paused = false;
        emit pausedChanged();
    }
    m_pausedAll.clear();
    if (!m_all.isEmpty())
    {
        m_all.clear();
        emit totalCountChanged();
    }
    if (m_rows.isEmpty())
        return;
    beginResetModel();
    m_rows.clear();
    m_rowById.clear();
    endResetModel();
    emit countChanged();
}

bool DeviceListModel::categoryShown(const Row &r) const
{
    switch (r.node.kind)
    {
    case BACKEND_KIND_BLE_DEVICE:
        return m_showLeAdv;
    case BACKEND_KIND_BLE_CONNECTION:
        return m_showLeConn;
    case BACKEND_KIND_BREDR_DISCOVERED:
        return m_showBredrDisc;
    case BACKEND_KIND_BREDR_DEVICE:
    case BACKEND_KIND_BREDR_CONNECTION:
    default:
        return m_showBredrConn;
    }
}

bool DeviceListModel::textMatches(const Row &r) const
{
    if (m_filterText.isEmpty())
        return true;
    const auto has = [this](const QString &s) {
        return !s.isEmpty() && s.contains(m_filterText, Qt::CaseInsensitive);
    };
    return has(r.addr) || has(r.bdaddr) || has(r.displayName) || has(r.oui) ||
           has(r.manufacturer) || has(r.device) || has(identifierLabelFor(r));
}

QVector<DeviceListModel::Row> DeviceListModel::visibleRows(const QVector<Row> &src) const
{
    qint64 newest = 0;
    if (m_staleSeconds > 0)
        for (const Row &r : src)
            newest = qMax(newest, r.lastSeenMs);
    const qint64 cutoff = newest - qint64(m_staleSeconds) * 1000;
    const auto fresh = [&](const Row &r) {
        return m_staleSeconds <= 0 || r.lastSeenMs >= cutoff;
    };

    /* Piconets stay whole: a connection is keyed by both its group id and
     * its own id (members may carry either, see assign_tree_flags). A
     * search hit on any member keeps the connection; a shown connection
     * shows its (fresh) members whatever the search. */
    QSet<quint64> connKeys, memberHits, shownConn;
    for (const Row &r : src)
    {
        if (isPiconetConnection(r))
        {
            connKeys.insert(r.node.group_id);
            connKeys.insert(r.node.id);
        }
        else if (isPiconetMember(r) && textMatches(r))
            memberHits.insert(r.node.group_id);
    }
    for (const Row &r : src)
    {
        if (!isPiconetConnection(r) || !categoryShown(r) || !fresh(r))
            continue;
        if (textMatches(r) || memberHits.contains(r.node.group_id) ||
            memberHits.contains(r.node.id))
        {
            shownConn.insert(r.node.group_id);
            shownConn.insert(r.node.id);
        }
    }

    QVector<Row> out;
    out.reserve(src.size());
    for (const Row &r : src)
    {
        bool show;
        if (isPiconetConnection(r))
            show = shownConn.contains(r.node.group_id);
        else if (isPiconetMember(r) && connKeys.contains(r.node.group_id))
            show = shownConn.contains(r.node.group_id) && fresh(r);
        else
            show = categoryShown(r) && fresh(r) && textMatches(r);
        if (show)
            out.append(r);
    }
    assignTreeFlags(out);
    return out;
}

void DeviceListModel::setFilterFlag(bool &flag, bool on)
{
    if (flag == on)
        return;
    flag = on;
    emit filterChanged();
    publish();
}

void DeviceListModel::setFilterText(const QString &t)
{
    const QString v = t.trimmed();
    if (v == m_filterText)
        return;
    m_filterText = v;
    emit filterChanged();
    publish();
}

void DeviceListModel::setShowLeAdvertisers(bool on) { setFilterFlag(m_showLeAdv, on); }
void DeviceListModel::setShowLeConnections(bool on) { setFilterFlag(m_showLeConn, on); }
void DeviceListModel::setShowBredrConnections(bool on) { setFilterFlag(m_showBredrConn, on); }
void DeviceListModel::setShowBredrDiscoverable(bool on) { setFilterFlag(m_showBredrDisc, on); }

void DeviceListModel::setStaleSeconds(int sec)
{
    sec = qMax(0, sec);
    if (sec == m_staleSeconds)
        return;
    m_staleSeconds = sec;
    emit filterChanged();
    publish();
}

void DeviceListModel::setPaused(bool on)
{
    if (on == m_paused)
        return;
    m_paused = on;
    if (on)
        m_pausedAll = m_all;
    else
        m_pausedAll.clear();
    emit pausedChanged();
    if (!on)
        publish();
}

namespace
{

/* Split a ", "-joined display list into items, ignoring separators nested
 * inside (), [] or <> (e.g. "3 custom 128-bit [uuid, ...]"). */
QStringList splitDisplayList(const QString &s)
{
    QStringList out;
    int depth = 0;
    int start = 0;
    for (int i = 0; i < s.size(); i++)
    {
        const QChar c = s.at(i);
        if (c == u'(' || c == u'[' || c == u'<')
            depth++;
        else if ((c == u')' || c == u']' || c == u'>') && depth > 0)
            depth--;
        else if (depth == 0 && c == u',' && i + 1 < s.size() && s.at(i + 1) == u' ')
        {
            const QString item = s.mid(start, i - start).trimmed();
            if (!item.isEmpty())
                out.append(item);
            start = i + 2;
            i++;
        }
    }
    const QString tail = s.mid(start).trimmed();
    if (!tail.isEmpty())
        out.append(tail);
    return out;
}

/* bt_lmp_features_format() output: "<name> <name> ...". */
QStringList splitFeatureNames(const QString &s)
{
    QStringList out;
    int pos = 0;
    while (true)
    {
        const int open = s.indexOf(u'<', pos);
        if (open < 0)
            break;
        const int close = s.indexOf(u'>', open + 1);
        if (close < 0)
            break;
        out.append(s.mid(open + 1, close - open - 1));
        pos = close + 1;
    }
    return out;
}

} // namespace

/* Each detail item: {section, field, value, kind, sub, list}.
 *   kind "text"  - value shown as wrapped text
 *   kind "chips" - list shown as wrapping tags (after sub, when set);
 *                  value stays the plain joined text used for copying
 *   kind "afh"   - value is the 79-char '#'/'.'/'?' AFH map, drawn as a grid */
QVariantList DeviceListModel::detailFor(int index) const
{
    if (index < 0 || index >= m_rows.size())
        return {};

    const Row &r = m_rows.at(index);
    QVariantList out;
    QString section;

    auto addItem = [&out, &section](const QString &field, const QVariant &value,
                                    const QString &kind, const QString &sub,
                                    const QStringList &list)
    {
        QVariantMap m;
        m.insert(QStringLiteral("section"), section);
        m.insert(QStringLiteral("field"), field);
        m.insert(QStringLiteral("value"), value.toString());
        m.insert(QStringLiteral("kind"), kind);
        m.insert(QStringLiteral("sub"), sub);
        m.insert(QStringLiteral("list"), list);
        out.append(m);
    };
    auto add = [&addItem](const QString &field, const QVariant &value)
    {
        addItem(field, value, QStringLiteral("text"), QString(), {});
    };
    auto addList = [&addItem, &add](const QString &field, const QString &joined)
    {
        const QStringList items = splitDisplayList(joined);
        if (items.size() <= 1)
            add(field, joined);
        else
            addItem(field, joined, QStringLiteral("chips"), QString(), items);
    };

    section = QStringLiteral("Identity");
    add(QStringLiteral("Protocol"), r.proto);
    if (isPiconetMember(r))
    {
        /* Members: the piconet (UAP+LAP), and for the central its full
         * address; a peripheral's address is never on air. */
        add(QStringLiteral("Piconet"), r.addr);
        if (!r.bdaddr.isEmpty())
            add(QStringLiteral("Address"), r.bdaddr);
    }
    else
    {
        add(QStringLiteral("Address"), r.addr);
    }
    if (!r.oui.isEmpty())
        add(QStringLiteral("OUI"), r.oui);
    add(QStringLiteral("Device"), r.device);
    if (!r.displayName.isEmpty())
        add(QStringLiteral("Device Name"), r.displayName);
    if (!r.manufacturer.isEmpty())
        add(QStringLiteral("Manufacturer"), r.manufacturer);
    if (r.discoverable)
        add(QStringLiteral("Discoverable"),
            QStringLiteral("yes (answered an inquiry from the local adapter)"));

    section = QStringLiteral("Classification");
    if (!r.services.isEmpty())
        addList(QStringLiteral("Services"), r.services);
    if (!r.appearance.isEmpty())
        add(QStringLiteral("Appearance"), r.appearance);
    if (!r.flags.isEmpty())
        addList(QStringLiteral("Flags"), r.flags);
    if (!r.codMajor.isEmpty())
    {
        add(QStringLiteral("Major Class"), r.codMajor);
        add(QStringLiteral("Minor Class"), r.codMinor);
        if (!r.codServices.isEmpty())
            addList(QStringLiteral("Service Classes"), r.codServices);
    }
    else if (!r.deviceClass.isEmpty())
    {
        add(QStringLiteral("Class of Device"), r.deviceClass);
    }
    if (r.txPowerValid)
        add(QStringLiteral("Tx Power"),
            QString::number(r.txPower) + QStringLiteral(" dBm"));

    section = QStringLiteral("Activity");
    const bool inquiryRow = r.node.kind == BACKEND_KIND_BREDR_DISCOVERED;
    add(inquiryRow ? QStringLiteral("RSSI (adapter)") : QStringLiteral("RSSI (1s avg)"),
        r.rssiValid ? QString::number(r.rssiDb, 'f', 1) + QStringLiteral(" dBm")
                    : QStringLiteral("--"));
    if (inquiryRow)
    {
        add(QStringLiteral("Inquiry responses"), QVariant::fromValue(r.packetsSeen));
    }
    else
    {
        add(QStringLiteral("Packets seen"), QVariant::fromValue(r.packetsSeen));
        add(QStringLiteral("Packet rate"),
            QString::number(r.lastRate) + QStringLiteral("/s"));
    }
    add(QStringLiteral("First seen"), formatLastSeen(r.firstSeenMs));
    add(QStringLiteral("Last seen"),  formatLastSeen(r.lastSeenMs));

    /* Probe results (Central and discoverable rows). */
    if (!r.activeStatus.isEmpty())
    {
        section = QStringLiteral("Active Info");
        add(QStringLiteral("Status"), r.activeStatus);
        if (!r.lmpVersion.isEmpty())
            add(QStringLiteral("LMP Version"), r.lmpVersion);
        for (const QVariant &v : r.lmpFeatures)
        {
            const QVariantMap page = v.toMap();
            const int p = page.value(QStringLiteral("page")).toInt();
            const QString hex = page.value(QStringLiteral("hex")).toString();
            const QStringList names =
                splitFeatureNames(page.value(QStringLiteral("names")).toString());
            const QString field = QStringLiteral("Features p%1").arg(p);
            if (names.isEmpty())
                add(field, hex);
            else
                addItem(field, hex + QStringLiteral(" (") + names.join(QStringLiteral(", "))
                                   + QStringLiteral(")"),
                        QStringLiteral("chips"), hex, names);
        }
    }

    if (isPiconetMember(r) && r.node.lt_slot != BACKEND_LT_SLOT_CENTRAL &&
        r.escoState != BACKEND_ESCO_NONE)
    {
        section = QStringLiteral("Logical Transport");
        if (r.escoState == BACKEND_ESCO_YES)
        {
            add(QStringLiteral("Transport"), QStringLiteral("eSCO (synchronous, own LT_ADDR)"));
            add(QStringLiteral("Interval"),
                r.escoInterval > 0
                    ? QStringLiteral("\u2248 %1 slots (%2 ms)")
                          .arg(r.escoInterval)
                          .arg(r.escoInterval * 0.625, 0, 'f', 2)
                    : QStringLiteral("--"));
            add(QStringLiteral("Same device"),
                QStringLiteral("also has an ACL LT_ADDR in this piconet (not identified)"));
        }
        else
        {
            add(QStringLiteral("Transport"),
                QStringLiteral("HV3 or EV3 (SCO/eSCO undetermined)"));
        }
    }

    if (isPiconetConnection(r))
    {
        section = QStringLiteral("Link");
        add(QStringLiteral("Piconet CLK"),
            r.bredrClock.isEmpty() ? QStringLiteral("--") : r.bredrClock);
        if (r.bredrUapFromHop)
            add(QStringLiteral("UAP source"), QStringLiteral("hop sequence"));
        add(QStringLiteral("PHYs"),
            r.phyMix.isEmpty() ? QStringLiteral("--") : r.phyMix);
        if (r.bredrClockValid)
        {
            add(QStringLiteral("AFH channels"),
                QStringLiteral("%1 used, %2 unused, %3 unknown")
                    .arg(r.afhUsed).arg(r.afhUnused)
                    .arg(79 - r.afhUsed - r.afhUnused));
            if (!r.afhMap.isEmpty())
                addItem(QStringLiteral("AFH map"), r.afhMap, QStringLiteral("afh"),
                        QString(), {});
        }
    }

    if (r.proto == QStringLiteral("LE") && r.device == QStringLiteral("connection"))
    {
        section = QStringLiteral("Link");
        if (r.crcInitConfirmed)
            add(QStringLiteral("CRC Init"),
                QStringLiteral("0x")
                    + QStringLiteral("%1").arg(r.crcInit, 6, 16, QChar('0')).toUpper());
        else
            add(QStringLiteral("CRC Init candidates"),
                QVariant::fromValue(r.crcInitCandidates));
        add(QStringLiteral("PHYs"),
            r.phyMix.isEmpty() ? QStringLiteral("--") : r.phyMix);
    }

    return out;
}

QVariantList DeviceListModel::packetTypesFor(int index, int direction) const
{
    if (index < 0 || index >= m_rows.size())
        return {};
    struct Slice { QString name; qulonglong count; };
    QVector<Slice> slices;
    for (const QVariant &v : m_rows.at(index).pktTypes)
    {
        const QVariantMap t = v.toMap();
        const qulonglong from = t.value(QStringLiteral("fromCentral")).toULongLong();
        const qulonglong to = t.value(QStringLiteral("toCentral")).toULongLong();
        const qulonglong und = t.value(QStringLiteral("undirected")).toULongLong();
        const qulonglong n = direction == 1 ? from : direction == 2 ? to : from + to + und;
        if (n == 0)
            continue;
        slices.append({t.value(QStringLiteral("name")).toString(), n});
    }
    std::sort(slices.begin(), slices.end(),
              [](const Slice &a, const Slice &b) {
                  return a.count != b.count ? a.count > b.count : a.name < b.name;
              });
    QVariantList out;
    for (const Slice &s : slices)
    {
        QVariantMap m;
        m.insert(QStringLiteral("name"), s.name);
        m.insert(QStringLiteral("count"), s.count);
        out.append(m);
    }
    return out;
}

bool DeviceListModel::isLtAddrRow(int index) const
{
    if (index < 0 || index >= m_rows.size())
        return false;
    const Row &r = m_rows.at(index);
    return isPiconetMember(r) && r.node.lt_slot != BACKEND_LT_SLOT_CENTRAL;
}

bool DeviceListModel::isCentralRow(int index) const
{
    if (index < 0 || index >= m_rows.size())
        return false;
    const Row &r = m_rows.at(index);
    return isPiconetMember(r) && r.node.lt_slot == BACKEND_LT_SLOT_CENTRAL;
}

QVariantList DeviceListModel::rssiSeriesFor(int index) const
{
    if (index < 0 || index >= m_rows.size())
        return {};
    const Row &r = m_rows.at(index);
    QVariantList out;
    out.reserve(r.avgSeries.size());
    for (const QPointF &p : r.avgSeries)
        out.append(QVariant::fromValue(p));
    return out;
}

QVariantList DeviceListModel::rssiRawSeriesFor(int index) const
{
    Q_UNUSED(index);
    return {};
}

qint64 DeviceListModel::firstFrameMsFor(int index) const
{
    if (index < 0 || index >= m_rows.size())
        return 0;
    return m_rows.at(index).firstFrameMs;
}

int DeviceListModel::rowForDeviceId(qint64 id) const
{
    return m_rowById.value(id, -1);
}

qint64 DeviceListModel::deviceIdAt(int row) const
{
    if (row < 0 || row >= m_rows.size())
        return 0;
    return m_rows.at(row).id;
}

void DeviceListModel::setSortRoleName(const QString &name)
{
    if (m_sortRoleName == name)
        return;
    m_sortRoleName = name;
    emit sortRoleNameChanged();
    maybeResort();
}

void DeviceListModel::setSortOrder(Qt::SortOrder order)
{
    if (m_sortOrder == order)
        return;
    m_sortOrder = order;
    emit sortOrderChanged();
    maybeResort();
}

void DeviceListModel::sortBy(const QString &roleName, Qt::SortOrder order)
{
    const bool roleChanged = (m_sortRoleName != roleName);
    const bool orderChanged = (m_sortOrder != order);
    if (!roleChanged && !orderChanged)
        return;

    m_sortRoleName = roleName;
    m_sortOrder = order;
    if (roleChanged) emit sortRoleNameChanged();
    if (orderChanged) emit sortOrderChanged();
    maybeResort();
}

QString DeviceListModel::typeLabelFor(const Row &r)
{
    return QString::fromUtf8(
        backend_device_type_label(&r.node, r.addrType.toUtf8().constData()));
}

QString DeviceListModel::identifierLabelFor(const Row &r)
{
    char buf[BACKEND_ADDR_TEXT_LEN + BACKEND_NAME_TEXT_LEN];
    backend_device_identifier(&r.node, r.addr.toUtf8().constData(),
                              r.device.toUtf8().constData(),
                              r.displayName.toUtf8().constData(),
                              buf, sizeof(buf));
    return QString::fromUtf8(buf);
}

bool DeviceListModel::isPiconetConnection(const Row &r)
{
    return backend_device_is_piconet_connection(&r.node) != 0;
}

bool DeviceListModel::isPiconetMember(const Row &r)
{
    return backend_device_is_piconet_member(&r.node) != 0;
}

int DeviceListModel::treeRank(const Row &r)
{
    return backend_device_tree_rank(&r.node);
}

void DeviceListModel::assignTreeFlags(QVector<Row> &rows)
{
    QVector<backend_device_node_t *> nodes;
    nodes.reserve(rows.size());
    for (Row &r : rows)
        nodes.append(&r.node);
    backend_device_assign_tree_flags(nodes.data(), (size_t)nodes.size());
}

QString DeviceListModel::formatLastSeen(qint64 ms)
{
    if (ms == 0)
        return QStringLiteral("--");
    const QDateTime dt = QDateTime::fromMSecsSinceEpoch(ms);
    const QString base = dt.toString(QStringLiteral("HH:mm:ss"));
    const int tenth = int((ms % 1000) / 100);
    return base + QStringLiteral(".") + QString::number(tenth);
}

bool DeviceListModel::lessThan(const Row &a, const Row &b) const
{
    const bool asc = (m_sortOrder == Qt::AscendingOrder);
    const auto cmpInt = [asc](qint64 l, qint64 r) { return asc ? (l < r) : (l > r); };
    const auto cmpStr = [asc](const QString &l, const QString &r) { return asc ? (l < r) : (l > r); };

    if (m_sortRoleName == QStringLiteral("rssi"))
    {
        const double l = a.rssiValid ? a.rssiDb : kRssiSentinel;
        const double r = b.rssiValid ? b.rssiDb : kRssiSentinel;
        const bool lS = (l <= kRssiSentinel);
        const bool rS = (r <= kRssiSentinel);
        if (lS && rS) return false;
        if (lS) return false;
        if (rS) return true;
        return asc ? (l < r) : (l > r);
    }

    if (m_sortRoleName == QStringLiteral("identifier"))
    {
        if (a.proto != b.proto)
            return cmpStr(a.proto, b.proto);
        // BR/EDR piconets stay contiguous: the connection renders expanded
        // with its members directly below (connection, Central, LT_ADDR N).
        // Grouped rows sort before ungrouped BR/EDR singletons (INQUIRY /
        // standalone) so a group is never split.
        if (a.proto == QStringLiteral("BR/EDR"))
        {
            const bool ag = isPiconetConnection(a) || isPiconetMember(a);
            const bool bg = isPiconetConnection(b) || isPiconetMember(b);
            if (ag && bg)
            {
                // Group identity is the stable piconet linkage, not the
                // address string: member rows force the UAP to known while
                // the connection shows 0x?? until UAP recovery, so addr
                // strings can disagree within one piconet. Piconets order
                // by LAP (addr suffix: the UAP prefix may disagree); the
                // numeric groupId only breaks LAP ties.
                if (a.node.group_id != b.node.group_id)
                {
                    const QString al = a.addr.length() >= 6
                                           ? a.addr.right(6)
                                           : a.addr;
                    const QString bl = b.addr.length() >= 6
                                           ? b.addr.right(6)
                                           : b.addr;
                    if (al != bl)
                        return cmpStr(al, bl);
                    if (asc)
                        return a.node.group_id < b.node.group_id;
                    return a.node.group_id > b.node.group_id;
                }
                // Parent always first; members Central then LT_ADDR numeric,
                // regardless of sort direction. Only piconet-to-piconet
                // order follows asc/desc.
                const int ra = treeRank(a);
                const int rb = treeRank(b);
                if (ra != rb)
                    return ra < rb;
                if (a.node.lt_slot != b.node.lt_slot)
                    return a.node.lt_slot < b.node.lt_slot;
                // Raw fields only: identifierLabelFor() embeds the ├─/└─
                // prefixes, which are assigned after sorting and would feed
                // stale flags back into the comparator.
                if (a.addr != b.addr)
                    return cmpStr(a.addr, b.addr);
                return cmpStr(a.device, b.device);
            }
            if (ag != bg)
                return ag ? true : false;
        }
        const QString ta = typeLabelFor(a);
        const QString tb = typeLabelFor(b);
        if (ta != tb)
            return cmpStr(ta, tb);
        return cmpStr(identifierLabelFor(a), identifierLabelFor(b));
    }

    if (m_sortRoleName == QStringLiteral("type"))
        return cmpStr(typeLabelFor(a), typeLabelFor(b));
    if (m_sortRoleName == QStringLiteral("proto"))
        return cmpStr(a.proto, b.proto);
    if (m_sortRoleName == QStringLiteral("lastSeen"))
        return cmpInt(a.lastSeenMs, b.lastSeenMs);
    if (m_sortRoleName == QStringLiteral("firstSeen"))
        return cmpInt(a.firstSeenMs, b.firstSeenMs);
    if (m_sortRoleName == QStringLiteral("packetsSeen"))
        return cmpInt(qint64(a.packetsSeen), qint64(b.packetsSeen));
    if (m_sortRoleName == QStringLiteral("packetRate"))
        return cmpInt(a.lastRate, b.lastRate);
    if (m_sortRoleName == QStringLiteral("txPower"))
    {
        if (a.txPowerValid != b.txPowerValid)
            return a.txPowerValid != 0;   // unknown last either way
        return cmpInt(a.txPower, b.txPower);
    }

    // Optional text columns: case-insensitive, empty values last.
    const QString ta = optionalText(a, m_sortRoleName);
    const QString tb = optionalText(b, m_sortRoleName);
    if (ta.isEmpty() != tb.isEmpty())
        return !ta.isEmpty();
    const int c = QString::compare(ta, tb, Qt::CaseInsensitive);
    return asc ? c < 0 : c > 0;
}

void DeviceListModel::maybeResort()
{
    const auto byColumn = [this](const Row &a, const Row &b) { return lessThan(a, b); };
    std::stable_sort(m_all.begin(), m_all.end(), byColumn);
    std::stable_sort(m_pausedAll.begin(), m_pausedAll.end(), byColumn);
    if (m_rows.size() < 2)
        return;

    QVector<qint64> before;
    before.reserve(m_rows.size());
    for (const Row &r : m_rows)
        before.append(r.id);

    std::stable_sort(m_rows.begin(), m_rows.end(),
                     [this](const Row &a, const Row &b) { return lessThan(a, b); });
    assignTreeFlags(m_rows);

    for (int i = 0; i < m_rows.size(); ++i)
    {
        if (m_rows.at(i).id != before.at(i))
        {
            rebuildLookup();
            emit layoutAboutToBeChanged();
            emit layoutChanged();
            return;
        }
    }
}

void DeviceListModel::rebuildLookup()
{
    m_rowById.clear();
    for (int i = 0; i < m_rows.size(); ++i)
        m_rowById.insert(m_rows.at(i).id, i);
}
