import QtCore
import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Supertooth
import QtGraphs

Item {
    id: root

    // Initialise the chart's time scale at creation. Until now loadChart() was only
    // invoked on user interaction (device click or timescale pick), so Qt Graphs
    // rendered axisX with its hardcoded 0.0..1.0 defaults — producing the "0.00 to
    // 1.00" x-axis for the no-selection/empty state. chartRangeSec (60.0) and
    // chartRangeIndex (3 => "1 min") are already consistent; loadChart(-1) simply
    // applies them now via the same code path that runs on device selection, so there
    // is exactly one place responsible for axis layout across empty + active states.
    Component.onCompleted: {
        root.loadLayout()
        root.loadFilters()
        root.loadChart(-1)
    }

    property var deviceModel: null

    // Export from the page toolbar; Main opens the save dialog.
    property bool canExport: false
    signal exportRequested(string format)

    // Selection is tracked by stable device ID, not row index, so that a
    // re-sort (header click or the 1 Hz tick re-ordering volatile RSSI/rate)
    // keeps the same device highlighted instead of latching onto whichever
    // device lands at the old row number. deviceId 0 means "no selection".
    property real selectedDeviceId: 0  // 64-bit entity id; exact as a double

    // Chart pane tab: 0 = RSSI over time, 1 = packet-type pie.
    property int chartTab: 0
    // Packet-type direction for LT_ADDR rows: 0 both, 1 sent by the
    // central (to the LT_ADDR), 2 sent by the LT_ADDR.
    property int pktDirection: 0
    // Slice names currently in the pie, in order (to update in place).
    property var pieNames: []
    // One color per type: up to 32 TYPE keys can occur, but a piconet shows
    // far fewer; 20 distinct colors before any repeat.
    readonly property var pieColors: ["#4EC9B0", "#569CD6", "#C586C0", "#DCDCAA",
        "#CE9178", "#9CDCFE", "#D16969", "#B5CEA8", "#D7BA7D", "#608B4E",
        "#646695", "#F44747", "#4FC1FF", "#FFB86C", "#BD93F9", "#50FA7B",
        "#FF79C6", "#8BE9FD", "#E9D66B", "#A0A0A0"]

    // "Unidentified" (header not dewhitened yet) is always a neutral grey.
    function sliceColor(name, i) {
        return name === "Unidentified" ? "#5a5a5a" : root.pieColors[i % root.pieColors.length]
    }

    function loadPie(idx) {
        var lt = deviceModel && idx >= 0 && deviceModel.isLtAddrRow(idx)
        pktDirectionRow.visible = lt
        var dir = lt ? root.pktDirection : 0
        var items = (deviceModel && idx >= 0) ? deviceModel.packetTypesFor(idx, dir) : []
        var total = 0
        for (var i = 0; i < items.length; i++) total += items[i].count
        if (items.length === 0) {
            pieSeries.clear()
            pieLegend.clear()
            root.pieNames = []
            pieEmptyLabel.text = idx < 0 ? "Select a BR/EDR device to view its packet types"
                                         : "No packet types counted yet (needs a tracked clock)"
            pieEmptyLabel.visible = true
            pieTotalLabel.text = ""
            return
        }
        pieEmptyLabel.visible = false
        pieTotalLabel.text = String(total)
        var same = items.length === root.pieNames.length
        for (i = 0; same && i < items.length; i++)
            same = items[i].name === root.pieNames[i]
        if (!same) {
            pieSeries.clear()
            var names = []
            for (i = 0; i < items.length; i++) {
                var sl = pieSeries.append(items[i].name, items[i].count)
                sl.color = root.sliceColor(items[i].name, i)
                sl.borderColor = "#1e1e1e"
                // No on-slice labels: Qt Graphs places outside labels by
                // angle only, so neighbouring small slices overlap. The
                // legend beside the pie names every slice instead.
                sl.labelVisible = false
                names.push(items[i].name)
            }
            root.pieNames = names
            pieLegend.clear()
            for (i = 0; i < items.length; i++)
                pieLegend.append({ name: items[i].name, swatch: root.sliceColor(items[i].name, i),
                                   count: 0, pct: "" })
        }
        for (i = 0; i < items.length; i++) {
            pieSeries.at(i).value = items[i].count
            pieLegend.setProperty(i, "count", items[i].count)
            var share = 100 * items[i].count / total
            pieLegend.setProperty(i, "pct", share < 0.05 ? "<0.1%" : share.toFixed(1) + "%")
        }
    }

    // Selectable chart time window (seconds). Defaults to 60s.
    property real chartRangeSec: 60.0

    // Current timescale selection index into rangeModel below (default = 1 min).
    // Drives both the displayed label and which row is checked in the picker popup.
    property int chartRangeIndex: 3

    property real tableWidth: 0
    readonly property int minColWidth: 20
    readonly property int handleHit: 6

    // Sort state lives in the DeviceListModel (sortRoleName/sortOrder
    // Q_PROPERTYs; the model owns the physical row ordering and re-sorts in
    // place via layoutChanged). The view is a pure reflector: it reads those
    // properties to render the header indicator and forwards clicks via
    // sortBy(). Keeping a single source of truth means the row index the view
    // sees IS the display row — no proxy, no second index space to desync.

    // Sort policy for a header click: toggling direction when re-clicking the
    // active column, otherwise adopting the column's default order. Execution
    // (re-ordering rows) is delegated to the proxy via sortBy(). Kept in the
    // view rather than the proxy because column ordering/default-order is a
    // view concern (see the `columns` ListModel below), not a model one.
    function headerClicked(i) {
        if (!deviceModel || i < 0 || !columns.get(i).sortable) return
        var role = columns.get(i).role
        var ord
        if (role === deviceModel.sortRoleName) {
            ord = (deviceModel.sortOrder === Qt.AscendingOrder)
                  ? Qt.DescendingOrder : Qt.AscendingOrder
        } else {
            ord = columns.get(i).defaultOrder === 1
                  ? Qt.DescendingOrder : Qt.AscendingOrder
        }
        deviceModel.sortBy(role, ord)
    }

    // Render-layer formatting: deviceModel now exposes comparable values
    // (double rssi, QDateTime lastSeen, qulonglong packetsSeen, int packetRate) so the proxy can
    // sort them numerically; the visible string is built here.
    function formatCell(role, value) {
        if (value === undefined || value === null) return ""
        if (role === "rssi") {
            var db = Number(value)
            return db <= -999 ? "--" : db.toFixed(1)
        }
        if (role === "lastSeen") {
            if (!value) return "--"
            var d = value instanceof Date ? value : new Date(value)
            if (!d || !d.getTime || d.getTime() === 0) return "--"
            function pad(n) { return (n < 10 ? "0" : "") + n }
            return pad(d.getHours()) + ":" + pad(d.getMinutes()) + ":"
                 + pad(d.getSeconds()) + "." + Math.floor(d.getMilliseconds() / 100)
        }
        if (role === "firstSeen") {
            // Same frozen-timestamp formatting as lastSeen so the column reads identically.
            return formatCell("lastSeen", value)
        }
        if (role === "packetRate") return Number(value) + "/s"
        if (role === "packetsSeen") return Number(value).toString()
        return String(value)
    }

    function colWidth(i) { return headerRow.colWidth(i) }
    function colX(i) { return headerRow.colX(i) }

    // The Device Info panel updates rows in place when the same device is
    // reloaded (1 Hz), keeping its scroll position and row selection;
    // a different device resets both.
    property real detailDeviceId: -1  // 64-bit entity id, like selectedDeviceId

    function loadDetail(idx) {
        var items = (deviceModel && idx >= 0) ? deviceModel.detailFor(idx) : []
        var sameDevice = detailDeviceId === root.selectedDeviceId
        detailDeviceId = root.selectedDeviceId
        deviceInfoPanel.setItems(items, sameDevice)
    }

    function configureTimeAxis() {
        // Configure the x-axis tick spacing and label format according to the
        // active time window. This is independent of device selection, so it
        // must be applied whenever chartRangeSec changes — otherwise Qt Graphs
        // falls back to min/max defaults that produce a degenerate axis in the
        // empty state (hundreds of tick lines / clustered "%.2f" labels).
        axisX.tickInterval = chartRangeSec >= 120 ? 30
                           : chartRangeSec >= 60 ? 10
                           : chartRangeSec >= 15 ? 5
                           : chartRangeSec >= 5  ? 1
                           : 1
        axisX.labelFormat = chartRangeSec >= 60 ? "%.0f" : "%.1f"
        axisX.labelDecimals = chartRangeSec >= 60 ? 0 : 1
    }

    function loadChart(idx) {
        if (root.chartTab === 1)
            loadPie(idx)
        if (!deviceModel || idx < 0) {
            rssiSeries.clear()
            rssiRawSeries.clear()
            axisX.min = 0.0
            axisX.max = chartRangeSec
            configureTimeAxis()
            emptyChartLabel.visible = true
            return
        }
        emptyChartLabel.visible = false
        var avg = deviceModel.rssiSeriesFor(idx)
        var raw = deviceModel.rssiRawSeriesFor(idx)
        rssiSeries.clear()
        rssiRawSeries.clear()
        // GraphsView's append(points) takes a list of QPointF.
        rssiSeries.append(avg)
        rssiRawSeries.append(raw)

        // Rolling window: anchor the right edge to "now" expressed in the
        // series' frame-relative seconds, slide the left edge by chartRangeSec.
        var firstMs = deviceModel.firstFrameMsFor(idx)
        var nowX = firstMs > 0 ? (Date.now() - firstMs) / 1000.0 : chartRangeSec
        if (nowX < chartRangeSec) nowX = chartRangeSec
        axisX.max = nowX
        axisX.min = nowX - chartRangeSec
        configureTimeAxis()

        // Auto-fit Y axis to the points currently inside the visible X
        // window, padded by 10% above max and 10% below min.
        var xMin = axisX.min
        var xMax = axisX.max
        var yMin = Infinity
        var yMax = -Infinity
        function scanForBounds(pts) {
            for (var i = 0; i < pts.length; i++) {
                var p = pts[i]
                if (p.x < xMin || p.x > xMax) continue
                if (p.y < yMin) yMin = p.y
                if (p.y > yMax) yMax = p.y
            }
        }
        scanForBounds(avg)
        scanForBounds(raw)
        if (yMin === Infinity || yMax === -Infinity) {
            // No visible samples — keep previous Y range.
        } else {
            var span = yMax - yMin
            if (span < 1.0) span = 1.0   // avoid a zero/flat range
            axisY.min = Math.floor((yMin - 0.1 * span) * 10) / 10
            axisY.max = Math.ceil((yMax + 0.1 * span) * 10) / 10
        }
    }

    // Re-resolve the selected device's ID to its current model row after any
    // model change that could have moved it (sort, insert, remove, reset).
    // Updates the highlight + chart-timer target; does NOT reload the detail
    // pane (the device hasn't changed, only its row position has).
    //
    // rowForDeviceId() is O(1) on the SAME model whose signals drive this,
    // and the model keeps its row<->id lookup consistent before any signal
    // is emitted, so -1 here genuinely means "removed or cleared" — there is
    // no mid-reorder window to misread.
    function selectedRow() {
        if (!deviceModel || selectedDeviceId === 0) return -1
        return deviceModel.rowForDeviceId(selectedDeviceId)
    }

    // The model emits layoutChanged / insert-rows / remove-rows as it
    // re-sorts live (up to once per second), and QQuickListView re-anchors
    // the viewport (contentY) to follow the re-sorted/current rows when it
    // processes those structural changes — this is what snaps the scroll bar
    // around "semi-randomly". Pin the user's scroll offset for a short window
    // around our model-driven re-selection so the list never jumps.
    property real scrollGuardY: -1

    function beginScrollGuard(savedY) {
        scrollGuardY = savedY
        scrollGuardTimer.restart()
    }

    function reanchorSelection() {
        var savedY = deviceListView.contentY
        root.reselectDevice()
        // Re-apply the saved offset on the next frame's layout pass and keep
        // re-applying for a short window in case the view re-anchors after
        // the delegate rebuild settles.
        Qt.callLater(function () { deviceListView.contentY = savedY })
        root.beginScrollGuard(savedY)
    }

    Timer {
        id: scrollGuardTimer
        interval: 100
        repeat: false
        onTriggered: root.scrollGuardY = -1
    }

    function reselectDevice() {
        var row = selectedRow()
        if (row < 0) {
            // Device was removed or the model was cleared.
            selectedDeviceId = 0
            deviceListView.currentIndex = -1
            deviceInfoPanel.clear()
            rssiSeries.clear()
            rssiRawSeries.clear()
            emptyChartLabel.visible = true
            return
        }
        deviceListView.currentIndex = row
    }

    // Select a row by display index: single path shared by mouse clicks
    // and keyboard navigation. Clamps to [0, count-1]. Resolves the row
    // to a stable device ID (via deviceIdAt) so the highlight survives
    // the 1 Hz live re-sort, then reloads detail + chart and scrolls
    // only if the row is off-screen (Contain preserves scrollGuard).
    function selectRow(row) {
        if (!deviceModel || deviceModel.count === 0) return
        row = Math.max(0, Math.min(row, deviceModel.count - 1))
        var id = deviceModel.deviceIdAt(row)
        if (id === 0) return
        selectedDeviceId = id
        deviceListView.currentIndex = row
        loadDetail(row)
        loadChart(row)
        deviceListView.positionViewAtIndex(row, ListView.Contain)
    }

    // Move selection relative to the live row. Re-resolves via
    // selectedRow() on every press so a 1 Hz re-sort between keypresses
    // can't strand us on a stale index. No selection + Down starts at
    // the top, + Up starts at the bottom; ends clamp (no wrap).
    function selectRelative(delta) {
        if (!deviceModel || deviceModel.count === 0) return
        var cur = selectedRow()
        if (cur < 0)
            selectRow(delta > 0 ? 0 : deviceModel.count - 1)
        else
            selectRow(cur + delta)
    }

    // Global while the Device tab is open (StackLayout hides inactive
    // children, so root.visible is true only on the Device tab). Window
    // context on purpose: arrows keep working after clicking the chart
    // or info pane, per UX decision.
    Shortcut {
        sequences: ["Up"]
        enabled: root.visible
        onActivated: root.selectRelative(-1)
    }
    Shortcut {
        sequences: ["Down"]
        enabled: root.visible
        onActivated: root.selectRelative(1)
    }

    // Periodically re-read the chart series so newly-captured frames are
    // painted and the rolling window keeps sliding forward even when no
    // frames arrive (so the trace visibly advances in time). Resolves the
    // selection to a live row via rowForDeviceId() rather than trusting a
    // possibly-stale ListView currentIndex, and refreshes the Device Info
    // pane so its values (RSSI, rate, last seen) track the 1 Hz model tick.
    Timer {
        id: chartRefreshTimer
        interval: 1000
        repeat: true
        running: root.selectedDeviceId > 0
        onTriggered: {
            var row = root.selectedRow()
            root.loadChart(row)
            if (row >= 0)
                root.loadDetail(row)
        }
    }

// Every column the table can show, in default order. `shown` is the
    // default visibility; the user's order, visibility and widths live in
    // layoutModel (saved in Settings) and `columns` holds the shown ones.
    // defaultOrder: 0 = Qt.AscendingOrder, 1 = Qt.DescendingOrder.
    readonly property var columnCatalog: [
        { title: "RSSI",            role: "rssi",         width: 70,  hAlign: 1, color: "#b5cea8", sortable: false, defaultOrder: 1, shown: true },
        { title: "Protocol",        role: "proto",        width: 80,  hAlign: 1, color: "#dcdcaa", sortable: true,  defaultOrder: 0, shown: true },
        { title: "Type",            role: "type",         width: 130, hAlign: 1, color: "#c586c0", sortable: true,  defaultOrder: 0, shown: true },
        { title: "Identifier",      role: "identifier",   width: 170, hAlign: 1, color: "#569cd6", sortable: true,  defaultOrder: 0, shown: true },
        { title: "First Seen",      role: "firstSeen",    width: 120, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: true },
        { title: "Last Seen",       role: "lastSeen",     width: 120, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: true },
        { title: "Packets",         role: "packetsSeen",  width: 90,  hAlign: 1, color: "#9cdcfe", sortable: true,  defaultOrder: 1, shown: true },
        { title: "Packet Rate",     role: "packetRate",   width: 100, hAlign: 1, color: "#9cdcfe", sortable: false, defaultOrder: 1, shown: true },
        { title: "Address",         role: "address",      width: 150, hAlign: 1, color: "#569cd6", sortable: true,  defaultOrder: 0, shown: false },
        { title: "Vendor",          role: "vendor",       width: 150, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "Name",            role: "displayName",  width: 150, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "Manufacturer",    role: "manufacturer", width: 150, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "Services",        role: "services",     width: 200, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "Address Type",    role: "addrType",     width: 110, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "TX Power",        role: "txPower",      width: 80,  hAlign: 1, color: "#b5cea8", sortable: true,  defaultOrder: 1, shown: false },
        { title: "Class of Device", role: "deviceClass",  width: 160, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "CRC Init",        role: "crcInit",      width: 90,  hAlign: 1, color: "#ce9178", sortable: true,  defaultOrder: 0, shown: false },
        { title: "Clock",           role: "clock",        width: 110, hAlign: 1, color: "#ce9178", sortable: true,  defaultOrder: 0, shown: false },
        { title: "PHYs",            role: "phyMix",       width: 140, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false },
        { title: "LMP Version",     role: "lmpVersion",   width: 180, hAlign: 1, color: "#cccccc", sortable: true,  defaultOrder: 0, shown: false }
    ]

    function catalogEntry(role) {
        for (var i = 0; i < columnCatalog.length; i++)
            if (columnCatalog[i].role === role) return columnCatalog[i]
        return null
    }

    // User layout: every catalog column, in display order.
    ListModel { id: layoutModel }
    // Shown columns, as the header and rows render them.
    ListModel { id: columns }

    Settings {
        id: columnSettings
        category: "DeviceList"
        property string columnLayout: ""
        property bool showLeAdvertisers: true
        property bool showLeConnections: true
        property bool showBredrConnections: true
        property bool showBredrDiscoverable: true
        property int staleSeconds: 0
    }

    // Filter state lives in the model; the kind toggles and the stale
    // window are saved (search text and Pause are not).
    readonly property bool filtersActive: deviceModel
        && (!deviceModel.showLeAdvertisers || !deviceModel.showLeConnections
            || !deviceModel.showBredrConnections || !deviceModel.showBredrDiscoverable
            || deviceModel.staleSeconds > 0)
    readonly property int activeFilterCount: !deviceModel ? 0
        : (deviceModel.showLeAdvertisers ? 0 : 1) + (deviceModel.showLeConnections ? 0 : 1)
          + (deviceModel.showBredrConnections ? 0 : 1) + (deviceModel.showBredrDiscoverable ? 0 : 1)
          + (deviceModel.staleSeconds > 0 ? 1 : 0)
    readonly property bool anyFilter: filtersActive || searchField.text.length > 0

    function loadFilters() {
        if (!deviceModel) return
        // Read every saved value first: each assignment below saves the
        // model's whole filter state back (onFilterChanged).
        var c = columnSettings
        var saved = [c.showLeAdvertisers, c.showLeConnections, c.showBredrConnections,
                     c.showBredrDiscoverable, c.staleSeconds]
        deviceModel.showLeAdvertisers = saved[0]
        deviceModel.showLeConnections = saved[1]
        deviceModel.showBredrConnections = saved[2]
        deviceModel.showBredrDiscoverable = saved[3]
        deviceModel.staleSeconds = saved[4]
    }

    function clearFilters() {
        searchField.text = ""
        if (!deviceModel) return
        deviceModel.filterText = ""
        deviceModel.showLeAdvertisers = true
        deviceModel.showLeConnections = true
        deviceModel.showBredrConnections = true
        deviceModel.showBredrDiscoverable = true
        deviceModel.staleSeconds = 0
    }

    Connections {
        target: root.deviceModel
        function onFilterChanged() {
            var m = root.deviceModel
            columnSettings.showLeAdvertisers = m.showLeAdvertisers
            columnSettings.showLeConnections = m.showLeConnections
            columnSettings.showBredrConnections = m.showBredrConnections
            columnSettings.showBredrDiscoverable = m.showBredrDiscoverable
            columnSettings.staleSeconds = m.staleSeconds
        }
    }

    // Search applies shortly after typing stops.
    Timer {
        id: searchTimer
        interval: 150
        onTriggered: if (root.deviceModel) root.deviceModel.filterText = searchField.text
    }

    Shortcut {
        sequence: "Ctrl+F"
        enabled: root.visible
        onActivated: { searchField.forceActiveFocus(); searchField.selectAll() }
    }

    function setDefaultLayout() {
        layoutModel.clear()
        for (var i = 0; i < columnCatalog.length; i++) {
            var c = columnCatalog[i]
            layoutModel.append({ role: c.role, title: c.title, shown: c.shown, width: c.width })
        }
    }

    // Saved layout merged with the catalog: unknown roles are dropped and
    // columns added since the save are appended with their defaults.
    function loadLayout() {
        var saved = []
        try { saved = JSON.parse(columnSettings.columnLayout || "[]") } catch (e) { saved = [] }
        layoutModel.clear()
        var seen = {}
        for (var i = 0; i < saved.length; i++) {
            var c = catalogEntry(saved[i].role)
            if (!c || seen[c.role]) continue
            seen[c.role] = true
            var w = Number(saved[i].width)
            layoutModel.append({ role: c.role, title: c.title, shown: saved[i].shown === true,
                                 width: w >= minColWidth ? w : c.width })
        }
        for (var k = 0; k < columnCatalog.length; k++)
            if (!seen[columnCatalog[k].role]) {
                var d = columnCatalog[k]
                layoutModel.append({ role: d.role, title: d.title, shown: d.shown, width: d.width })
            }
        var any = false
        for (var j = 0; j < layoutModel.count; j++) any = any || layoutModel.get(j).shown
        if (!any) setDefaultLayout()
        applyLayout()
    }

    // Widths dragged in the header go back into the layout.
    function syncWidths() {
        for (var i = 0; i < columns.count; i++) {
            var role = columns.get(i).role
            for (var j = 0; j < layoutModel.count; j++)
                if (layoutModel.get(j).role === role) {
                    layoutModel.setProperty(j, "width", columns.get(i).width)
                    break
                }
        }
    }

    function applyLayout() {
        columns.clear()
        for (var i = 0; i < layoutModel.count; i++) {
            var l = layoutModel.get(i)
            if (!l.shown) continue
            var c = catalogEntry(l.role)
            columns.append({ title: c.title, role: c.role, width: l.width, hAlign: c.hAlign,
                             color: c.color, sortable: c.sortable, defaultOrder: c.defaultOrder })
        }
    }

    function saveLayout() {
        var out = []
        for (var i = 0; i < layoutModel.count; i++) {
            var l = layoutModel.get(i)
            out.push({ role: l.role, shown: l.shown, width: l.width })
        }
        columnSettings.columnLayout = JSON.stringify(out)
    }

    // Save widths shortly after a header drag changes them.
    Connections {
        target: columns
        function onDataChanged() { widthSaveTimer.restart() }
    }
    Timer {
        id: widthSaveTimer
        interval: 500
        onTriggered: { root.syncWidths(); root.saveLayout() }
    }

    // Available chart time windows. Order must match the on-disk rangeModel below,
    // which was previously embedded in the old ComboBox. Kept at root scope so both
    // the timescale label and the picker Popup can bind to it as a single source of truth.
    ListModel {
        id: rangeModel
        ListElement { label: "5 s";   secs: 5 }
        ListElement { label: "15 s";  secs: 15 }
        ListElement { label: "30 s";  secs: 30 }
        ListElement { label: "1 min"; secs: 60 }
        ListElement { label: "2 min"; secs: 120 }
        ListElement { label: "5 min"; secs: 300 }
    }

    PageToolbar {
        id: toolbar
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: parent.top
        canExport: root.canExport
        exportNoun: qsTr("devices")
        txtExports: [
            { text: qsTr("Identifiers…"), format: "txt-identifier" },
            { text: qsTr("BD_ADDRs…"),    format: "txt-bdaddr" },
            { text: qsTr("LAPs…"),        format: "txt-lap" },
            { text: qsTr("AdvAs…"),       format: "txt-adva" }
        ]
        onExportRequested: function (format) { root.exportRequested(format) }

        actions: [
            ToolButton {
                id: columnsButton
                Layout.fillHeight: true
                font.pixelSize: 12
                leftPadding: 10
                rightPadding: 10
                topPadding: 0
                bottomPadding: 0
                text: qsTr("Columns \u25BE")
                contentItem: Label {
                    text: columnsButton.text
                    font: columnsButton.font
                    color: "#cccccc"
                    verticalAlignment: Text.AlignVCenter
                    horizontalAlignment: Text.AlignHCenter
                }
                background: Rectangle {
                    radius: 3
                    color: columnManager.visible || columnsButton.pressed ? "#3a3a3d"
                         : columnsButton.hovered ? "#2f2f32" : "transparent"
                }
                onClicked: {
                    if (columnManager.visible) {
                        columnManager.close()
                        return
                    }
                    root.syncWidths()
                    columnManager.open()
                }
            },
            ToolButton {
                id: filtersButton
                Layout.fillHeight: true
                font.pixelSize: 12
                leftPadding: 10
                rightPadding: 10
                topPadding: 0
                bottomPadding: 0
                text: root.activeFilterCount > 0
                      ? qsTr("Filters (%1) \u25BE").arg(root.activeFilterCount)
                      : qsTr("Filters \u25BE")
                contentItem: Label {
                    text: filtersButton.text
                    font: filtersButton.font
                    color: root.activeFilterCount > 0 ? "#3794ff" : "#cccccc"
                    verticalAlignment: Text.AlignVCenter
                    horizontalAlignment: Text.AlignHCenter
                }
                background: Rectangle {
                    radius: 3
                    color: filterPopup.visible || filtersButton.pressed ? "#3a3a3d"
                         : filtersButton.hovered ? "#2f2f32" : "transparent"
                }
                onClicked: filterPopup.visible ? filterPopup.close() : filterPopup.open()
            },
            TextField {
                id: searchField
                Layout.preferredWidth: 200
                Layout.preferredHeight: 22
                Layout.alignment: Qt.AlignVCenter
                Layout.leftMargin: 6
                font.pixelSize: 12
                leftPadding: 8
                rightPadding: clearSearch.visible ? 22 : 8
                topPadding: 0
                bottomPadding: 0
                verticalAlignment: TextInput.AlignVCenter
                color: "#cccccc"
                // Own placeholder: Material floats placeholderText above
                // the field once text is typed.
                Label {
                    visible: searchField.text.length === 0
                    anchors.left: parent.left
                    anchors.leftMargin: searchField.leftPadding
                    anchors.verticalCenter: parent.verticalCenter
                    text: qsTr("Search devices (Ctrl+F)")
                    color: "#6a6a6a"
                    font.pixelSize: 12
                }
                selectByMouse: true
                background: Rectangle {
                    radius: 3
                    color: "#1e1e1e"
                    border.color: searchField.activeFocus ? "#3794ff" : "#454545"
                }
                onTextChanged: searchTimer.restart()
                Keys.onEscapePressed: {
                    text = ""
                    focus = false
                }
                Label {
                    id: clearSearch
                    visible: searchField.text.length > 0
                    anchors.right: parent.right
                    anchors.rightMargin: 6
                    anchors.verticalCenter: parent.verticalCenter
                    text: "\u2715"
                    color: clearSearchArea.containsMouse ? "#ffffff" : "#8a8a8a"
                    font.pixelSize: 11
                    MouseArea {
                        id: clearSearchArea
                        anchors.fill: parent
                        anchors.margins: -4
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: searchField.text = ""
                    }
                }
            }
        ]

        Label {
            id: clearFiltersLink
            visible: root.anyFilter
            Layout.alignment: Qt.AlignVCenter
            text: qsTr("Clear filters")
            font.pixelSize: 12
            color: clearFiltersArea.containsMouse ? "#ffffff" : "#3794ff"
            MouseArea {
                id: clearFiltersArea
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: root.clearFilters()
            }
        }
        Label {
            Layout.alignment: Qt.AlignVCenter
            readonly property int n: root.deviceModel ? root.deviceModel.count : 0
            readonly property int total: root.deviceModel ? root.deviceModel.totalCount : 0
            readonly property string noun: (n === total ? n : total) === 1 ? qsTr("device") : qsTr("devices")
            text: (n === total ? qsTr("%1 %2").arg(n).arg(noun)
                               : qsTr("%1 of %2 %3").arg(n).arg(total).arg(noun))
                  + (root.deviceModel && root.deviceModel.paused ? qsTr(" \u00B7 paused") : "")
            font.pixelSize: 12
            color: root.deviceModel && root.deviceModel.paused ? "#d7ba7d" : "#9a9a9a"
        }
        // Freeze / resume the list. Icons are drawn (the pause glyph comes
        // from a fallback font that sits higher than the label).
        ToolButton {
            id: pauseButton
            readonly property bool paused: root.deviceModel ? root.deviceModel.paused : false
            Layout.fillHeight: true
            font.pixelSize: 12
            leftPadding: 10
            rightPadding: 10
            topPadding: 0
            bottomPadding: 0
            text: paused ? qsTr("Resume") : qsTr("Pause")
            contentItem: Item {
                implicitWidth: pauseIcon.width + 6 + pauseLabel.implicitWidth
                implicitHeight: pauseLabel.implicitHeight
                Item {
                    id: pauseIcon
                    width: 9
                    height: 10
                    anchors.left: parent.left
                    anchors.verticalCenter: parent.verticalCenter
                    readonly property color ink: pauseLabel.color
                    // Pause: two bars.
                    Rectangle { visible: !pauseButton.paused; x: 0; width: 3; height: parent.height; color: pauseIcon.ink }
                    Rectangle { visible: !pauseButton.paused; x: 6; width: 3; height: parent.height; color: pauseIcon.ink }
                    // Resume: a play triangle.
                    Canvas {
                        visible: pauseButton.paused
                        anchors.fill: parent
                        onPaint: {
                            var ctx = getContext("2d")
                            ctx.reset()
                            ctx.fillStyle = pauseIcon.ink
                            ctx.beginPath()
                            ctx.moveTo(0, 0)
                            ctx.lineTo(width, height / 2)
                            ctx.lineTo(0, height)
                            ctx.closePath()
                            ctx.fill()
                        }
                        onVisibleChanged: requestPaint()
                    }
                }
                Label {
                    id: pauseLabel
                    anchors.left: pauseIcon.right
                    anchors.leftMargin: 6
                    anchors.verticalCenter: parent.verticalCenter
                    text: pauseButton.text
                    font: pauseButton.font
                    color: pauseButton.paused ? "#ffffff" : "#cccccc"
                }
            }
            background: Rectangle {
                radius: 3
                color: pauseButton.paused ? "#7a5a14"
                     : pauseButton.pressed ? "#3a3a3d"
                     : pauseButton.hovered ? "#2f2f32" : "transparent"
            }
            onClicked: if (root.deviceModel) root.deviceModel.paused = !paused
        }
    }

    // Each popup is parented to its button and ignores presses on it
    // (CloseOnPressOutsideParent), so clicking the button again closes it
    // instead of closing on press and reopening on release.
    DeviceFilterPopup {
        id: filterPopup
        parent: filtersButton
        y: filtersButton.height
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutsideParent
        model: root.deviceModel
    }

    ColumnManager {
        id: columnManager
        parent: columnsButton
        y: columnsButton.height
        closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutsideParent
        layoutModel: layoutModel
        onLayoutEdited: { root.applyLayout(); root.saveLayout() }
        onResetRequested: { root.setDefaultLayout(); root.applyLayout(); root.saveLayout() }
    }

    SplitView {
        id: mainSplit
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.top: toolbar.bottom
        anchors.bottom: parent.bottom
        orientation: Qt.Horizontal
        handle: Rectangle {
            implicitWidth: 4
            color: SplitHandle.pressed ? "#444" : (SplitHandle.hovered ? "#333" : "#222")
        }

        // ---- Table pane ------------------------------------------------
        Rectangle {
            id: deviceListPane
            color: "#1e1e1e"
            SplitView.preferredWidth: parent.width * 0.5
            SplitView.minimumWidth: 200
            onWidthChanged: root.tableWidth = width

            ColumnLayout {
                anchors.fill: parent
                spacing: 0

                // The header scrolls with the rows: it is as wide as the
                // table and shifted by the list's horizontal offset.
                Item {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 24
                    clip: true
                    ResizableHeader {
                        id: headerRow
                        x: -deviceListView.contentX
                        width: contentWidth
                        height: parent.height
                        overflow: true
                        columnModel: columns
                        tableWidth: root.tableWidth
                        minColWidth: root.minColWidth
                        handleHit: root.handleHit
                        sortRole: deviceModel ? deviceModel.sortRoleName : ""
                        sortAscending: !deviceModel || deviceModel.sortOrder === Qt.AscendingOrder
                        onColumnClicked: function (index) { root.headerClicked(index) }
                    }
                }

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 1
                    color: "#000000"
                }

                ListView {
                    id: deviceListView
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    clip: true
                    model: root.deviceModel
                    // Scrolls sideways when the columns are wider than the
                    // pane (the header follows contentX).
                    contentWidth: headerRow.contentWidth
                    flickableDirection: Flickable.AutoFlickDirection
                    boundsBehavior: Flickable.StopAtBounds
                    readonly property real maxContentX: Math.max(0, contentWidth - width)
                    onMaxContentXChanged: if (contentX > maxContentX) contentX = maxContentX

                    // Shift+wheel scrolls sideways (a plain wheel stays
                    // vertical; touchpads scroll both ways natively).
                    WheelHandler {
                        acceptedModifiers: Qt.ShiftModifier
                        acceptedDevices: PointerDevice.Mouse
                        onWheel: function (event) {
                            var d = event.angleDelta.y !== 0 ? event.angleDelta.y : event.angleDelta.x
                            var lv = deviceListView
                            lv.contentX = Math.max(0, Math.min(lv.maxContentX, lv.contentX - d))
                            event.accepted = true
                        }
                    }

                    // Selection highlight must NOT drive scrolling. reselectDevice()
                    // reassigns currentIndex on every model re-sort/insert/remove,
                    // and with the default highlightFollowsCurrentItem=true Qt would
                    // snap the viewport to whichever row the selected device moved to
                    // — a frequent, semi-random "jump to top" under the 1 Hz live
                    // re-sort. Keeping the two decoupled lets the highlight track the
                    // selected device while the user's scroll position is left alone.
                    highlightFollowsCurrentItem: false

                    // Pin the user's scroll offset for a short window around
                    // model-driven re-selection. Without this, QQuickListView
                    // re-anchors contentY to follow re-sorted rows when it
                    // processes layoutChanged/insert/remove, yanking the view
                    // around under a live capture.
                    onContentYChanged: {
                        if (root.scrollGuardY >= 0 && contentY !== root.scrollGuardY)
                            contentY = root.scrollGuardY
                    }

                    ScrollBar.vertical: ScrollBar {
                        policy: ScrollBar.AsNeeded
                    }
                    // Always shown while columns overflow, so it is clear
                    // there is more to the right (AsNeeded only shows while
                    // scrolling or hovered).
                    ScrollBar.horizontal: ScrollBar {
                        policy: deviceListView.maxContentX > 0 ? ScrollBar.AlwaysOn
                                                               : ScrollBar.AlwaysOff
                    }

                    // Re-resolve the selected device to its new proxy row
                    // whenever the model re-orders (sort, 1 Hz tick re-sort)
                    // or gains/loses rows. The detail pane is NOT reloaded
                    // here — the device identity hasn't changed, only its row
                    // position; the chart refresh timer picks up the new row
                    // on its next tick.
                    Connections {
                        target: root.deviceModel
                        function onLayoutChanged() { root.reanchorSelection() }
                        function onRowsInserted() { root.reanchorSelection() }
                        function onRowsRemoved() { root.reanchorSelection() }
                        function onModelReset() { root.reanchorSelection() }
                    }

                    Label {
                        // Centred on the visible pane, not the scrolled content.
                        parent: deviceListView
                        anchors.centerIn: parent
                        visible: !deviceModel || deviceModel.count === 0
                        text: "No devices — start a capture to populate"
                        color: "#858585"
                    }

                    delegate: Rectangle {
                        id: rowDelegate
                        width: Math.max(deviceListView.width, headerRow.contentWidth)
                        height: 22
                        color: deviceListView.currentIndex === index ? "#094771" : (index % 2 === 0 ? "#1e1e1e" : "#252525")
                        clip: true

                        // Cells read live role values by column role
                        // (rowModel[role]); each binding tracks its role, so
                        // a dataChanged (e.g. a BLE local name landing in
                        // Identifier) repaints the row instead of showing a
                        // stale snapshot, whatever order the columns are in.
                        property var rowModel: model

                        // BR/EDR piconet tree state is encoded in the
                        // identifier prefix (├─/└─ child). The
                        // model hardcodes the expanded layout, so the view
                        // only reflects it with emphasis.
                        // All connections (BR/EDR with or without members,
                        // LE) render bold; members/standalone rows do not.
                        property bool isConnection: String(rowModel.type) === "CONN"
                        // A piconet Central that answered an HCI inquiry.
                        property bool discoverableBadge: discoverable === true

                        MouseArea {
                            anchors.fill: parent
                            onClicked: {
                                root.selectRow(index)
                            }
                        }

                        Repeater {
                            model: columns
                            Rectangle {
                                id: cell
                                // This column's entry, from the Repeater's own
                                // model data: columns.get(index) is briefly
                                // undefined while the layout is rebuilt.
                                readonly property string colRole: model.role || ""
                                readonly property color colColor: model.color || "#cccccc"
                                readonly property int colAlign: model.hAlign || Text.AlignLeft
                                x: colX(index)
                                width: colWidth(index)
                                height: rowDelegate.height
                                color: "transparent"
                                Label {
                                    anchors.fill: parent
                                    text: cell.colRole === "" ? ""
                                          : formatCell(cell.colRole, rowDelegate.rowModel[cell.colRole])
                                    color: cell.colColor
                                    horizontalAlignment: cell.colAlign
                                    verticalAlignment: Text.AlignVCenter
                                    leftPadding: 8
                                    rightPadding: discBadge.visible ? discBadge.width + 12 : 8
                                    font.bold: cell.colRole === "identifier"
                                               && rowDelegate.isConnection
                                    elide: Text.ElideRight
                                    clip: true
                                }
                                Rectangle {
                                    id: discBadge
                                    visible: cell.colRole === "identifier"
                                             && rowDelegate.discoverableBadge
                                    anchors.right: parent.right
                                    anchors.rightMargin: 6
                                    anchors.verticalCenter: parent.verticalCenter
                                    width: discBadgeText.implicitWidth + 8
                                    height: 14
                                    radius: 3
                                    color: "#2e5a3a"
                                    Label {
                                        id: discBadgeText
                                        anchors.centerIn: parent
                                        text: "DISCOVERABLE"
                                        font.pixelSize: 9
                                        color: "#9be0a8"
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // ---- Right column: chart stacked above device info ------------
        SplitView {
            id: rightSplit
            SplitView.preferredWidth: parent.width * 0.5
            SplitView.minimumWidth: 200
            orientation: Qt.Vertical
            handle: Rectangle {
                implicitHeight: 4
                color: SplitHandle.pressed ? "#444" : (SplitHandle.hovered ? "#333" : "#222")
            }

            // ---- RSSI chart pane ---------------------------------------
            Rectangle {
                id: chartPane
                color: "#1e1e1e"
                SplitView.preferredHeight: parent.height * 0.55
                // The pane itself may shrink to nothing; its content keeps a
                // usable size and is clipped (slides out under the handle /
                // off the right edge) instead of squashing the charts.
                SplitView.minimumHeight: 0
                clip: true

                // Smallest size the RSSI chart and the pie + its 250 px
                // legend stay readable at.
                readonly property int contentMinWidth: 520
                readonly property int contentMinHeight: 320

                ColumnLayout {
                    x: 0
                    y: 0
                    width: Math.max(parent.width, chartPane.contentMinWidth)
                    height: Math.max(parent.height, chartPane.contentMinHeight)
                    spacing: 0

                    Rectangle {
                        id: chartHeader
                        Layout.fillWidth: true
                        Layout.preferredHeight: 24
                        color: "#2d2d2d"

                        Row {
                            anchors.left: parent.left
                            anchors.top: parent.top
                            anchors.bottom: parent.bottom
                            leftPadding: 4
                            spacing: 2
                            Repeater {
                                model: ["RSSI over time", "Packet Types"]
                                delegate: Rectangle {
                                    required property int index
                                    required property string modelData
                                    height: parent.height
                                    width: tabLabel.implicitWidth + 16
                                    color: root.chartTab === index ? "#1e1e1e" : "transparent"
                                    Label {
                                        id: tabLabel
                                        anchors.centerIn: parent
                                        text: modelData
                                        font.bold: true
                                        color: root.chartTab === index ? "#ffffff"
                                               : tabMA.containsMouse ? "#cccccc" : "#858585"
                                    }
                                    MouseArea {
                                        id: tabMA
                                        anchors.fill: parent
                                        hoverEnabled: true
                                        cursorShape: Qt.PointingHandCursor
                                        onClicked: {
                                            root.chartTab = index
                                            root.loadChart(root.selectedRow())
                                        }
                                    }
                                }
                            }
                        }

                        Row {
                            id: pktDirectionRow
                            visible: false
                            anchors.right: parent.right
                            anchors.top: parent.top
                            anchors.bottom: parent.bottom
                            rightPadding: 8
                            spacing: 10
                            Repeater {
                                model: ["Both", "To LT_ADDR", "From LT_ADDR"]
                                delegate: Label {
                                    required property int index
                                    required property string modelData
                                    visible: root.chartTab === 1
                                    anchors.verticalCenter: parent.verticalCenter
                                    text: modelData
                                    font.bold: root.pktDirection === index
                                    color: root.pktDirection === index ? "#ffffff"
                                           : dirMA.containsMouse ? "#cccccc" : "#858585"
                                    MouseArea {
                                        id: dirMA
                                        anchors.fill: parent
                                        hoverEnabled: true
                                        cursorShape: Qt.PointingHandCursor
                                        onClicked: {
                                            root.pktDirection = index
                                            root.loadPie(root.selectedRow())
                                        }
                                    }
                                }
                            }
                        }

        		Label {
                            id: chartRangeHintLabel
                            visible: root.chartTab === 0
                            anchors.right: chartRangeValueLabel.left
                            anchors.verticalCenter: parent.verticalCenter
                            leftPadding: 8
                            rightPadding: 6
                            text: "Window:"
                            color: "#858585"
                            verticalAlignment: Text.AlignVCenter
                        }

                        Label {
                            id: chartRangeValueLabel
                            visible: root.chartTab === 0
                            anchors.right: parent.right
                            anchors.leftMargin: 4
                            anchors.verticalCenter: parent.verticalCenter
                            rightPadding: 10
                            text: rangeModel.get(root.chartRangeIndex).label
                            color: rangeSelectMA.containsMouse ? "#ffffff" : "#cccccc"
                            verticalAlignment: Text.AlignVCenter
                            font.bold: true
                        }

                        MouseArea {
                            id: rangeSelectMA
                            enabled: root.chartTab === 0
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            anchors.left: chartRangeValueLabel.left
                            anchors.right: chartRangeValueLabel.right
                            anchors.top: parent.top
                            anchors.bottom: parent.bottom
                            onClicked: function () {
                                var p = chartHeader.mapToItem(rangePicker.parent, 0, 0)
                                rangePicker.x = Math.round(p.x + chartRangeValueLabel.x - (rangeModel.count > 3 ? 12 : 0))
                                var maxX = chartPane.width - rangePicker.width - 8
                                if (maxX > 8 && rangePicker.x > maxX) rangePicker.x = maxX
                                rangePicker.y = Math.round(p.y + parent.height + 4)
                                rangePicker.open()
                            }
                        }

                        Popup {
                            id: rangePicker
                            // Lives within the RSSI pane so coordinates / stacking resolve correctly.
                            parent: Overlay.overlay
                            modal: true
                            focus: true
			    closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
			    margins: 0
                            width: 90
                            padding: 4
                            topMargin: 6

			    onAboutToShow: {
			    x = parent.width - width - 6
			    }

                            background: Rectangle { color: "#3c3c3c" }

                            property int rowHeight: 24

                            Column {
                                anchors.fill: parent
                                spacing: 2
                                Repeater {
                                    model: rangeModel
                                    delegate: ItemDelegate {
                                        width: parent.width
                                        height: rangePicker.rowHeight
                                        text: label
                                        highlighted: index === root.chartRangeIndex
                                        hoverEnabled: true
                                        onClicked: {
                                            root.chartRangeIndex = index
                                            root.chartRangeSec   = model.secs
                                            root.loadChart(root.selectedRow())
                                            rangePicker.close()
                                        }
                                    }
                                }
                            }
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true
                        Layout.preferredHeight: 1
                        color: "#000000"
                    }

                    ListModel { id: pieLegend }

                    Item {
                        id: piePane
                        visible: root.chartTab === 1
                        Layout.fillWidth: true
                        Layout.fillHeight: true

                        RowLayout {
                            anchors.fill: parent
                            spacing: 0
                            visible: !pieEmptyLabel.visible

                            GraphsView {
                                id: pieView
                                Layout.fillWidth: true
                                Layout.fillHeight: true

                                theme: GraphsTheme {
                                    colorScheme: GraphsTheme.ColorScheme.Dark
                                }

                                PieSeries {
                                    id: pieSeries
                                    pieSize: 0.85
                                    holeSize: 0.45
                                }
                            }

                            // Legend: every slice by name, share and count.
                            // Hovering a row pulls its slice out of the pie.
                            FontMetrics {
                                id: legendMetrics
                                font.family: "monospace"
                            }

                            ListView {
                                id: pieLegendView
                                Layout.preferredWidth: 250
                                Layout.fillHeight: true
                                Layout.topMargin: 8
                                Layout.bottomMargin: 8
                                Layout.rightMargin: 8
                                clip: true
                                model: pieLegend
                                boundsBehavior: Flickable.StopAtBounds
                                ScrollBar.vertical: ScrollBar { policy: ScrollBar.AsNeeded }
                                delegate: Rectangle {
                                    required property int index
                                    required property string name
                                    required property color swatch
                                    required property var count
                                    required property string pct
                                    width: pieLegendView.width
                                    height: 20
                                    color: legendMA.containsMouse ? "#2d2d2d" : "transparent"
                                    Rectangle {
                                        id: swatchBox
                                        anchors.left: parent.left
                                        anchors.leftMargin: 4
                                        anchors.verticalCenter: parent.verticalCenter
                                        width: 10; height: 10; radius: 2
                                        color: swatch
                                    }
                                    Label {
                                        anchors.left: swatchBox.right
                                        anchors.leftMargin: 6
                                        anchors.right: pctLabel.left
                                        anchors.verticalCenter: parent.verticalCenter
                                        text: name
                                        elide: Text.ElideRight
                                        color: "#cccccc"
                                    }
                                    // Share and count in separate fixed-width,
                                    // right-aligned monospace columns: a count
                                    // gaining a digit cannot shift the share.
                                    Label {
                                        id: pctLabel
                                        anchors.right: countLabel.left
                                        anchors.verticalCenter: parent.verticalCenter
                                        width: legendMetrics.advanceWidth("100.0%")
                                        horizontalAlignment: Text.AlignRight
                                        text: pct
                                        color: "#cccccc"
                                        font: legendMetrics.font
                                    }
                                    Label {
                                        id: countLabel
                                        anchors.right: parent.right
                                        anchors.rightMargin: 4
                                        anchors.verticalCenter: parent.verticalCenter
                                        width: legendMetrics.advanceWidth("  99999999")
                                        horizontalAlignment: Text.AlignRight
                                        text: count
                                        color: "#858585"
                                        font: legendMetrics.font
                                    }
                                    MouseArea {
                                        id: legendMA
                                        anchors.fill: parent
                                        hoverEnabled: true
                                        onContainsMouseChanged: {
                                            if (index < pieSeries.count)
                                                pieSeries.at(index).exploded = containsMouse
                                        }
                                    }
                                }
                            }
                        }

                        // Total in the hole. A sibling overlay, not a GraphsView
                        // child: those render beneath the series.
                        Label {
                            id: pieTotalLabel
                            visible: !pieEmptyLabel.visible
                            width: Math.min(pieView.width, pieView.height) * 0.3
                            x: pieView.x + (pieView.width - width) / 2
                            y: pieView.y + (pieView.height - height) / 2
                            color: "#cccccc"
                            font.pixelSize: 18
                            horizontalAlignment: Text.AlignHCenter
                            fontSizeMode: Text.HorizontalFit
                            minimumPixelSize: 9
                            text: ""
                        }

                        Label {
                            id: pieEmptyLabel
                            anchors.centerIn: parent
                            text: "Select a BR/EDR device to view its packet types"
                            color: "#858585"
                            visible: true
                        }
                    }

                    GraphsView {
                        id: graphsView
                        visible: root.chartTab === 0
                        Layout.fillWidth: true
                        Layout.fillHeight: true
			marginRight: 24

			theme: GraphsTheme {
			    colorScheme: GraphsTheme.ColorScheme.Dark
			}

                        axisX: ValueAxis {
                            id: axisX
                            min: 0.0
                            max: 1.0
                            titleText: "Time (s)"
                            tickInterval: 0.1
                            labelFormat: "%.2f"
                            labelDecimals: 2
                        }

                        axisY: ValueAxis {
                            id: axisY
                            min: -140.0
                            max: 0.0
			    //titleText: "RSSI" // text overlaps
                            tickInterval: 10
                            labelFormat: "%5.0f"
                            labelDecimals: 0
                        }

                        // Raw samples drawn first so the averaged line renders on top of it,
                        // making the average easier to read where they overlap.
                        LineSeries {
                            id: rssiRawSeries
                            color: "#9e9e9e"
                            opacity: 0.35
                            width: 1.0
                        }

                        LineSeries {
                            id: rssiSeries
                            color: "#4EC9B0"
                            width: 1.5
                        }

                        Label {
                            id: emptyChartLabel
                            anchors.centerIn: parent
                            text: "Select a device to view its RSSI history"
                            color: "#858585"
                            visible: true
                        }
                    }
                }
            }

            // ---- Device info pane --------------------------------------
            PropertyPanel {
                id: deviceInfoPanel
                title: "Device Info"
                emptyText: "Select a device to view its details"
                SplitView.preferredHeight: parent.height * 0.45
                SplitView.minimumHeight: 80
            }
        }
    }
}
