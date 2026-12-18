#ifndef DEVICE_LIST_MODEL_H
#define DEVICE_LIST_MODEL_H

#include <QAbstractListModel>
#include <QHash>
#include <QPointF>
#include <QSet>
#include <QString>
#include <QVariantList>
#include <QVector>

#include <qqmlintegration.h>

#include "backend_api.h"

/**
 * @brief QML-facing list model backing the DeviceListView table.
 *
 * Each row is a single observed radio entity: a BLE advertiser, a BR/EDR
 * connection member (central or a specific peripheral slot), a BR/EDR
 * connection, or an LE connection. Rows are produced by the core registries
 * and delivered via setRows() on a 1 Hz poll driven by ReceiverController
 * (which calls backend_session_poll_entities). The core supplies a stable
 * entity id, a 1-second average RSSI, and first/last-seen timestamps.
 *
 * The displayed RSSI (rssiDb) is the core's rolling 1-second average. The
 * RSSI chart shows that average sampled at the poll rate (the faint raw
 * per-frame series is no longer collected).
 *
 * roles exposed via data() return comparable primitive values so a
 * QSortFilterProxyModel can sort them numerically/lexically:
 *   - RssiRole      double; -999.0 sentinel means "no signal yet"
 *   - FirstSeenRole QDateTime; invalid means "never seen"
 *   - LastSeenRole  QDateTime; invalid means "never seen"
 *   - PacketsSeenRole qulonglong: frames seen (LE: CRC failures included)
 *   - PacketRateRole int (packets/second, derived from the poll delta)
 *   - AddressRole .. LmpVersionRole: QString, "" when unknown (optional
 *     columns; sortable as text with empty values last)
 *   - DiscoverableRole bool: a BR/EDR Central that answered an HCI inquiry
 *                   (devices in no piconet are Type DISCOVERABLE instead)
 */
class DeviceListModel : public QAbstractListModel
{
    Q_OBJECT
    QML_ELEMENT
    Q_PROPERTY(int count READ count NOTIFY countChanged)
    Q_PROPERTY(QString sortRoleName READ sortRoleName WRITE setSortRoleName
                   NOTIFY sortRoleNameChanged)
    Q_PROPERTY(Qt::SortOrder sortOrder READ sortOrder WRITE setSortOrder
                   NOTIFY sortOrderChanged)
    // Filtering: the model keeps every polled row; `count` is the rows
    // shown, `totalCount` all of them. Piconet members follow their
    // connection row (a search hit on a member keeps its whole piconet).
    Q_PROPERTY(int totalCount READ totalCount NOTIFY totalCountChanged)
    Q_PROPERTY(QString filterText READ filterText WRITE setFilterText
                   NOTIFY filterChanged)
    Q_PROPERTY(bool showLeAdvertisers READ showLeAdvertisers
                   WRITE setShowLeAdvertisers NOTIFY filterChanged)
    Q_PROPERTY(bool showLeConnections READ showLeConnections
                   WRITE setShowLeConnections NOTIFY filterChanged)
    Q_PROPERTY(bool showBredrConnections READ showBredrConnections
                   WRITE setShowBredrConnections NOTIFY filterChanged)
    Q_PROPERTY(bool showBredrDiscoverable READ showBredrDiscoverable
                   WRITE setShowBredrDiscoverable NOTIFY filterChanged)
    // Hide rows not seen in the last N seconds (0 = off), measured from the
    // newest row's last-seen time so replays and stopped sessions work.
    Q_PROPERTY(int staleSeconds READ staleSeconds WRITE setStaleSeconds
                   NOTIFY filterChanged)
    // Paused: polls still update the full list (RSSI history, totalCount),
    // but the shown rows stay frozen until resumed.
    Q_PROPERTY(bool paused READ paused WRITE setPaused NOTIFY pausedChanged)

public:
    enum Roles {
        RssiRole = Qt::UserRole + 1,
        ProtoRole,
        TypeRole,
        AddrRole,
        DeviceRole,
        IdentifierRole,
        FirstSeenRole,
        LastSeenRole,
        PacketsSeenRole,
        PacketRateRole,
        DeviceIdRole,
        DiscoverableRole,
        // Optional columns (hidden by default, see the column manager).
        AddressRole,        // full BD_ADDR when known, else the core address
        VendorRole,         // IEEE OUI vendor
        DisplayNameRole,    // BLE local name / remote name
        ManufacturerRole,
        ServicesRole,
        AddrTypeRole,       // BLE address type / adv subtype
        TxPowerRole,        // "N dBm" or ""
        DeviceClassRole,    // Class of Device
        CrcInitRole,        // LE connection CRCInit ("0x..", "" otherwise)
        ClockRole,          // BR/EDR piconet clock
        PhyMixRole,
        LmpVersionRole,
    };
    Q_ENUM(Roles)

    explicit DeviceListModel(QObject *parent = nullptr);
    ~DeviceListModel() override = default;

    int rowCount(const QModelIndex &parent = QModelIndex()) const override;
    QVariant data(const QModelIndex &index, int role = Qt::DisplayRole) const override;
    QHash<int, QByteArray> roleNames() const override;

    int count() const { return m_rows.size(); }
    int totalCount() const { return m_all.size(); }

    QString filterText() const { return m_filterText; }
    void setFilterText(const QString &t);
    bool showLeAdvertisers() const { return m_showLeAdv; }
    void setShowLeAdvertisers(bool on);
    bool showLeConnections() const { return m_showLeConn; }
    void setShowLeConnections(bool on);
    bool showBredrConnections() const { return m_showBredrConn; }
    void setShowBredrConnections(bool on);
    bool showBredrDiscoverable() const { return m_showBredrDisc; }
    void setShowBredrDiscoverable(bool on);
    int staleSeconds() const { return m_staleSeconds; }
    void setStaleSeconds(int s);
    bool paused() const { return m_paused; }
    void setPaused(bool on);

    QString sortRoleName() const { return m_sortRoleName; }
    void setSortRoleName(const QString &name);

    Qt::SortOrder sortOrder() const { return m_sortOrder; }
    void setSortOrder(Qt::SortOrder order);

    Q_INVOKABLE void sortBy(const QString &roleName, Qt::SortOrder order);

    Q_INVOKABLE int rowForDeviceId(qint64 id) const;
    Q_INVOKABLE qint64 deviceIdAt(int row) const;

    /// Sentinel for "no RSSI yet" (pinned to bottom of any RSSI sort).
    static constexpr double kRssiSentinel = -999.0;

    /// Replace the model contents with the polled entity list (4 Hz).
    Q_INVOKABLE void setRows(const QVariantList &rows);

    /// Clear all rows and resume (called when a new capture starts).
    Q_INVOKABLE void clear();

    Q_INVOKABLE QVariantList detailFor(int index) const;
    /// Smoothed-average RSSI time series (1 s average sampled per poll).
    Q_INVOKABLE QVariantList rssiSeriesFor(int index) const;
    /// Raw per-frame RSSI series (no longer collected; returns empty).
    Q_INVOKABLE QVariantList rssiRawSeriesFor(int index) const;
    Q_INVOKABLE qint64 firstFrameMsFor(int index) const;
    /// BR/EDR packet types of row @p index as [{name, count}], every type
    /// seen (piconet rows include "Unidentified": packets whose header was
    /// not dewhitened yet), largest first. @p direction: 0 both,
    /// 1 sent by the central, 2 sent by peripherals.
    Q_INVOKABLE QVariantList packetTypesFor(int index, int direction) const;
    /// Row @p index is a BR/EDR LT_ADDR row (a To/From split applies).
    Q_INVOKABLE bool isLtAddrRow(int index) const;
    /// Row @p index is a BR/EDR Central row (only what it sent is counted).
    Q_INVOKABLE bool isCentralRow(int index) const;

signals:
    void countChanged();
    void sortRoleNameChanged();
    void sortOrderChanged();
    void totalCountChanged();
    void filterChanged();
    void pausedChanged();

private:
    struct Row
    {
        qint64 id = 0;                  // stable per-session identity (backend entity id)
        QString proto;                  // "BR/EDR" / "LE"
        QString addr;                   // core addr_str (BR/EDR: piconet 0xUULLLLLL)
        QString bdaddr;                 // BR/EDR Central: full MAC-style address
        QString oui;                    // its IEEE vendor, when the NAP is known
        QString device;                 // core label ("Central"/"LT_ADDR N"/...)
        QString addrType;               // BLE adv subtype / ""
        QString displayName;            // BLE local name (if any)
        QString manufacturer;           // BLE manufacturer (if any)
        QString services;               // merged advertised services
        QString appearance;             // GAP appearance (if any)
        QString flags;                  // AD flags description (if any)
        QString deviceClass;            // Class of Device (if advertised)
        QString codMajor, codMinor, codServices; // the same, split for detail
        int txPower = 0;                // AD Tx Power dBm
        int txPowerValid = 0;

        double rssiDb = qQNaN();       // 1 s average
        int    rssiValid = 0;
        qint64 firstFrameMs = 0;       // chart x=0 anchor
        qint64 lastSeenMs = 0;
        qint64 firstSeenMs = 0;
        unsigned long packetsSeen = 0;
        int lastRate = 0;               // packets in the last complete second (core)

        uint32_t crcInit = 0;           // BLE connection CRCInit
        int crcInitConfirmed = 0;       // 0 while still unconfirmed
        int crcInitCandidates = 0;      // distinct CRCInit candidates accumulated

        QString bredrClock;             // BR/EDR piconet full clock ("--" if unknown)
        int bredrClockValid = 0;
        int bredrUapFromHop = 0;        // UAP chosen from hop evidence
        QString afhMap;                 // 79 chars: '#' used, '.' unused, '?' unknown
        int afhUsed = 0;
        int afhUnused = 0;
        QString phyMix;                 // header packets per PHY ("--": none)
        QVariantList pktTypes;          // [{name, fromCentral, toCentral}]
        int escoState = 0;              // BACKEND_ESCO_* (LT_ADDR rows)
        int escoInterval = 0;           // eSCO interval in slots (0 unknown)

        int discoverable = 0;           // answered an HCI inquiry
        QString activeStatus;           // active info state ("" when off)
        QString lmpVersion;             // "5.3 (0xc), subversion 0x283"
        QVariantList lmpFeatures;       // [{page, hex, names}]

        // Kind, id, piconet linkage and tree flags for the shared
        // device-list rules (backend_device_*).
        backend_device_node_t node{};

        QVector<QPointF> avgSeries;     // (seconds, dB)
    };

    // Type/Identifier labels and the BR/EDR piconet tree (a connection with
    // its Central / LT_ADDR members beneath it) follow the core rules shared
    // with the CLI device table (backend_device_*).
    static QString typeLabelFor(const Row &r);
    // Text of an optional column (role name as in roleNames()), "" if none.
    static QString optionalText(const Row &r, const QString &roleName);
    static QString identifierLabelFor(const Row &r);
    static bool isPiconetConnection(const Row &r);
    static bool isPiconetMember(const Row &r);
    static int treeRank(const Row &r);
    // Rows must already be in display order.
    static void assignTreeFlags(QVector<Row> &rows);
    static QString formatLastSeen(qint64 ms);
    bool lessThan(const Row &a, const Row &b) const;
    static Row parseRow(const QVariantMap &m);
    QVector<Row> buildRows(const QVariantList &rows);
    bool hasSameIds(const QVector<Row> &next) const;
    void applySameIds(const QVector<Row> &next);
    void applyMembershipChange(const QVector<Row> &next);
    void emitAllRowsChanged();
    void maybeResort();
    void rebuildLookup();
    // Filtered copy of @p src (display order kept), tree flags assigned.
    QVector<Row> visibleRows(const QVector<Row> &src) const;
    bool categoryShown(const Row &r) const;
    bool textMatches(const Row &r) const;
    // Re-filter the current source (live list, or the paused snapshot)
    // into m_rows through the incremental update path.
    void publish();
    void setFilterFlag(bool &flag, bool on);

    static constexpr int kMaxSeriesPoints = 600;   // ~600 s at 1 Hz

    QVector<Row> m_rows;                   // shown rows (filtered)
    QVector<Row> m_all;                    // every polled row, sorted
    QVector<Row> m_pausedAll;              // m_all when paused (filter source)
    QHash<qint64, int> m_rowById;          // stable device id -> display row

    QString m_sortRoleName = QStringLiteral("identifier");
    Qt::SortOrder m_sortOrder = Qt::AscendingOrder;

    QString m_filterText;
    bool m_showLeAdv = true;
    bool m_showLeConn = true;
    bool m_showBredrConn = true;
    bool m_showBredrDisc = true;
    int m_staleSeconds = 0;
    bool m_paused = false;
};

#endif // DEVICE_LIST_MODEL_H
