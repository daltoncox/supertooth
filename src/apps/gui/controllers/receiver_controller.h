#ifndef RECEIVER_CONTROLLER_H
#define RECEIVER_CONTROLLER_H

#include <QObject>
#include <QString>
#include <QVariantList>
#include <QVariantMap>
#include <QTimer>
#include <QUrl>

#include <memory>
#include <thread>

#include <qqmlintegration.h>

#include "backend_api.h"

/**
 * @brief QML-facing controller that owns a receiver session lifecycle and
 *        bridges decoded frames from the C worker thread into Qt signals.
 *
 * start() spawns a std::thread running the blocking backend_session_run_*
 * function selected by @p sessionType (hybrid / LE / BR/EDR). The C
 * trampoline calls handleRow() on the worker thread; emitting frameDecoded()
 * from a non-Qt thread is delivered to Qt slots via a queued connection (the
 * controller lives in the main thread).
 *
 * Lifecycle: the worker thread is the only background thread and is always
 * joined before the controller is destroyed — by onFinish() after a normal
 * stop, or by ~ReceiverController() on teardown — so nothing ever calls back
 * into `this` after it is gone.
 */
class ReceiverController : public QObject
{
    Q_OBJECT
    QML_ELEMENT
    Q_PROPERTY(bool running READ running NOTIFY runningChanged)
    // Transitions, for the Start/Stop button's spinner: starting = from
    // start() until the radio streams (a BirriaSDR takeover or a bladeRF
    // open takes seconds); stopping = from stop() until the radio is torn
    // down. running() stays true through both.
    Q_PROPERTY(bool starting READ starting NOTIFY startingChanged)
    Q_PROPERTY(bool stopping READ stopping NOTIFY stoppingChanged)
    // There is a device list to export: the running session's, or the one
    // a stopped session left behind (snapshotted before teardown).
    Q_PROPERTY(bool canExportDevices READ canExportDevices NOTIFY canExportDevicesChanged)

public:
    explicit ReceiverController(QObject *parent = nullptr);
    ~ReceiverController() override;

    bool running() const { return m_running; }
    bool starting() const { return m_starting; }
    bool stopping() const { return m_stopping; }
    bool canExportDevices() const;

    /**
     * Start a capture session. @p config keys (missing keys take the
     * defaults in parentheses):
     *  - inputType    BACKEND_INPUT_HACKRF / _BLADERF (HackRF)
     *  - deviceId     device identifier, "" = default device ("")
     *  - sessionType  BACKEND_SESSION_HYBRID / _BLE / _BREDR (hybrid)
     *  - channelCount channels in the window: LE RF channels for LE
     *                 sessions, BR/EDR channels otherwise (1)
     *  - bottomChannel lowest channel of the window, same units (0)
     *  - enableLe     hybrid only: decode LE over the BR/EDR span (true)
     *  - enforceCrc   drop LE frames whose CRC fails (true)
     *  - acErrors     max BR/EDR access-code bit errors (0 = strict)
     *  - fullClockSolving  BR/EDR full clock + AFH map from hops (true)
     *  - lePhys            LE PHY mask, BACKEND_LE_PHY_* (0 = all)
     *  - probeNames   ask piconet centrals for their name over a local
     *                 adapter (false; no privileges needed)
     *  - probeExtended  also read LMP version / manufacturer / features
     *                 (false; may show a polkit prompt)
     *  - probeDiscoverable  HCI inquiry for discoverable devices while no
     *                 probe is due (false; no privileges needed)
     *  - pageDiscoverable  let the probes page found devices (false:
     *                 a device only the inquiry found is never paged; it is
     *                 known from its inquiry responses / EIR alone)
     *  - discoverInterval  seconds between inquiries: 10, 30, 60, 120 or
     *                 300 (30)
     *  - hciDev       adapter index N of hciN for the probes (0)
     *  - hciAddr      its address; preferred, since a USB adapter's index
     *                 changes when the kernel resets it or it is replugged
     *  - hackrfLna, hackrfVga, hackrfAmp   HackRF gains (24, 18, false)
     *  - bladerfGain  bladeRF overall RX gain dB (30)
     *  - birriaLna / birriaLpf / birriaDig  BirriaSDR raw gain codes (core defaults)
     * Gains are clamped to each device's grid by the backend.
     * @return true if the session was started (or already running).
     */
    Q_INVOKABLE bool start(const QVariantMap &config);
    /** Request the running session to stop and join the worker thread. */
    Q_INVOKABLE void stop();
    /** Local Bluetooth adapters: [{devId, name, addr, up, label}]. */
    Q_INVOKABLE QVariantList hciAdapters() const;
    /** True when hci@p hciDev is the Bluetooth controller of the receiver
     *  (@p inputType = BACKEND_INPUT_*, @p deviceId), which a session takes
     *  over (a BirriaSDR dongle's own MediaTek adapter). */
    Q_INVOKABLE bool inputOwnsHci(int inputType, const QString &deviceId,
                                  int hciDev) const;
    /**
     * Write the device list to @p file (a local file URL or path):
     * @p format "csv" (every scalar field) or "json" (everything, nested
     * data included). While running it is a snapshot of that moment;
     * after a stop, the list as the session ended.
     * @return "" on success, else an error message for the user.
     */
    Q_INVOKABLE QString exportDevices(const QUrl &file, const QString &format);

signals:
    void frameDecoded(const QVariantMap &row);
    void devicesUpdated(const QVariantList &entities);
    void runningChanged();
    void startingChanged();
    void stoppingChanged();
    void canExportDevicesChanged();
    void errorOccurred(const QString &message);
    /** The radio could not be used: no device to start on, or the session
     *  failed before capturing (open/configure/start). Emitted alongside
     *  errorOccurred(). */
    void deviceFailed(const QString &message);
    /** Outcome of opening the probe adapter: ok = false when a requested
     *  probe is unavailable (namesOnly = the others still run). */
    void activeInfoStatus(bool ok, bool namesOnly, const QString &message);

private:
    static void rowTrampoline(const backend_row_t *row, void *user);
    static void statusTrampoline(int ok, const char *message, void *user);
    static void startedTrampoline(void *user);
    // Runs on the worker thread; builds a QVariantMap and emits frameDecoded().
    void handleRow(const backend_row_t *row);
    // Runs on the main thread once the worker has finished; joins the worker
    // and releases the session, then flips running() to false.
    void onFinish(int result);
    void setRunning(bool running);
    void setStarting(bool starting);
    void setStopping(bool stopping);
    // 1 Hz poll: snapshot the core trackers and emit devicesUpdated().
    void pollDevices();

    void setLastDevices(backend_device_snapshot_t *snap);

    backend_session_t *m_session = nullptr;
    // Device list of the last stopped session (nullptr once a new one starts).
    backend_device_snapshot_t *m_lastDevices = nullptr;
    std::unique_ptr<std::thread> m_thread;
    bool m_running = false;
    bool m_starting = false;
    bool m_stopping = false;
    QTimer m_poll;
};

#endif // RECEIVER_CONTROLLER_H

