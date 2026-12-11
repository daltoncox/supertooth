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
    Component.onCompleted: root.loadChart(-1)

    property var deviceModel: null

    // Selection is tracked by stable device ID, not row index, so that a
    // re-sort (header click or the 1 Hz tick re-ordering volatile RSSI/rate)
    // keeps the same device highlighted instead of latching onto whichever
    // device lands at the old row number. deviceId 0 means "no selection".
    property real selectedDeviceId: 0  // 64-bit entity id; exact as a double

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
    // (double rssi, QDateTime lastSeen, int packetRate) so the proxy can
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
        return String(value)
    }

    function colWidth(i) { return headerRow.colWidth(i) }
    function colX(i) { return headerRow.colX(i) }

    // Device Info rows live in a ListModel updated in place: replacing the
    // view's model every 1 Hz tick would reset its scroll position to the
    // top. Same device + same fields -> only changed values are written;
    // otherwise rebuild, keeping the scroll offset for the same device.
    property real detailDeviceId: -1  // 64-bit entity id, like selectedDeviceId

    function loadDetail(idx) {
        var items = (deviceModel && idx >= 0) ? deviceModel.detailFor(idx) : []
        var sameDevice = detailDeviceId === root.selectedDeviceId
        detailDeviceId = root.selectedDeviceId
        var same = sameDevice && items.length === detailModel.count
        for (var i = 0; same && i < items.length; i++)
            same = detailModel.get(i).field === String(items[i].field)
        if (same) {
            for (var j = 0; j < items.length; j++) {
                var v = String(items[j].value)
                if (detailModel.get(j).value !== v)
                    detailModel.setProperty(j, "value", v)
            }
            return
        }
        var y = sameDevice ? deviceInfoView.contentY : 0
        detailModel.clear()
        for (var k = 0; k < items.length; k++)
            detailModel.append({ field: String(items[k].field), value: String(items[k].value) })
        Qt.callLater(function () {
            deviceInfoView.contentY = Math.max(0, Math.min(y,
                deviceInfoView.contentHeight - deviceInfoView.height))
        })
    }

    ListModel { id: detailModel }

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
            detailModel.clear()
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

ListModel {
        id: columns
        // defaultOrder: 0 = Qt.AscendingOrder, 1 = Qt.DescendingOrder.
        ListElement { title: "RSSI";         role: "rssi";        width: 70;  hAlign: 1; color: "#b5cea8"; sortable: false; defaultOrder: 1 }
        ListElement { title: "Protocol";     role: "proto";       width: 80;  hAlign: 1; color: "#dcdcaa"; sortable: true;  defaultOrder: 0 }
        ListElement { title: "Type";         role: "type";        width: 130;  hAlign: 1; color: "#c586c0"; sortable: true; defaultOrder: 0 }
        ListElement { title: "Identifier";    role: "identifier";  width: 170; hAlign: 1; color: "#569cd6"; sortable: true; defaultOrder: 0 }
         ListElement { title: "First Seen";    role: "firstSeen";   width: 120; hAlign: 1; color: "#cccccc"; sortable: true; defaultOrder: 0 }
         ListElement { title: "Last Seen";     role: "lastSeen";    width: 120; hAlign: 1; color: "#cccccc"; sortable: true; defaultOrder: 0 }
        ListElement { title: "Packet Rate";  role: "packetRate";  width: 100; hAlign: 1; color: "#9cdcfe"; sortable: false; defaultOrder: 1 }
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

    SplitView {
        id: mainSplit
        anchors.fill: parent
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

                ResizableHeader {
                    id: headerRow
                    Layout.fillWidth: true
                    Layout.preferredHeight: 24
                    columnModel: columns
                    tableWidth: root.tableWidth
                    minColWidth: root.minColWidth
                    handleHit: root.handleHit
                    sortRole: deviceModel ? deviceModel.sortRoleName : ""
                    sortAscending: !deviceModel || deviceModel.sortOrder === Qt.AscendingOrder
                    onColumnClicked: function (index) { root.headerClicked(index) }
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
                        anchors.centerIn: parent
                        visible: !deviceModel || deviceModel.count === 0
                        text: "No devices — start a capture to populate"
                        color: "#858585"
                    }

                    delegate: Rectangle {
                        id: rowDelegate
                        width: deviceListView.width
                        height: 22
                        color: deviceListView.currentIndex === index ? "#094771" : (index % 2 === 0 ? "#1e1e1e" : "#252525")
                        clip: true

                        // Column cells read live role values. The delegate's
                        // role properties (rssi, proto, ...) are exposed in the
                        // delegate scope, and this array binding re-evaluates
                        // whenever any of them changes — so a dataChanged (e.g.
                        // a BLE local name landing in Identifier) repaints the
                        // row instead of showing a stale snapshot.
                        property var cells: [rssi, proto, type, identifier, firstSeen, lastSeen, packetRate]

                        // BR/EDR piconet tree state is encoded in the
                        // identifier prefix (├─/└─ child). The
                        // model hardcodes the expanded layout, so the view
                        // only reflects it with emphasis.
                        // All connections (BR/EDR with or without members,
                        // LE) render bold; members/standalone rows do not.
                        property bool isConnection: String(cells[2]) === "CONN"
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
                                x: colX(index)
                                width: colWidth(index)
                                height: rowDelegate.height
                                color: "transparent"
                                Label {
                                    anchors.fill: parent
                                    text: formatCell(columns.get(index).role,
                                                     rowDelegate.cells[index])
                                    color: columns.get(index).color
                                    horizontalAlignment: columns.get(index).hAlign
                                    verticalAlignment: Text.AlignVCenter
                                    leftPadding: 8
                                    rightPadding: discBadge.visible ? discBadge.width + 12 : 8
                                    font.bold: columns.get(index).role === "identifier"
                                               && rowDelegate.isConnection
                                    elide: Text.ElideRight
                                    clip: true
                                }
                                Rectangle {
                                    id: discBadge
                                    visible: columns.get(index).role === "identifier"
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
                SplitView.minimumHeight: 80

                ColumnLayout {
                    anchors.fill: parent
                    spacing: 0

                    Rectangle {
                        id: chartHeader
                        Layout.fillWidth: true
                        Layout.preferredHeight: 24
                        color: "#2d2d2d"

                        Label {
                            anchors.left: parent.left
                            anchors.verticalCenter: parent.verticalCenter
                            leftPadding: 8
                            text: "RSSI over time"
                            color: "#cccccc"
                            verticalAlignment: Text.AlignVCenter
                            font.bold: true
                        }

        		Label {
                            id: chartRangeHintLabel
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

                    GraphsView {
                        id: graphsView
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
            Rectangle {
                id: deviceInfoPane
                color: "#1e1e1e"
                SplitView.preferredHeight: parent.height * 0.45
                SplitView.minimumHeight: 80

                ColumnLayout {
                    anchors.fill: parent
                    spacing: 0

                    Rectangle {
                        Layout.fillWidth: true
                        Layout.preferredHeight: 24
                        color: "#2d2d2d"
                        Label {
                            anchors.fill: parent
                            text: "Device Info"
                            color: "#cccccc"
                            verticalAlignment: Text.AlignVCenter
                            leftPadding: 8
                            font.bold: true
                        }
                    }

                    Rectangle {
                        Layout.fillWidth: true
                        Layout.preferredHeight: 1
                        color: "#000000"
                    }

                    ListView {
                        id: deviceInfoView
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        clip: true
                        model: detailModel
                        ScrollBar.vertical: ScrollBar { }

                        delegate: Rectangle {
                            width: deviceInfoView.width
                            height: Math.max(22, valueText.implicitHeight + 4)
                            color: "transparent"

                            RowLayout {
                                anchors.fill: parent
                                spacing: 8

                                TextEdit {
                                    text: model.field + ":"
                                    Layout.alignment: Qt.AlignTop
                                    topPadding: 3
                                    color: "#9cdcfe"
                                    readOnly: true
                                    selectByMouse: true
                                    Layout.preferredWidth: 160
                                    horizontalAlignment: TextEdit.AlignRight
                                    verticalAlignment: TextEdit.AlignVCenter
                                    rightPadding: 8
                                    wrapMode: TextEdit.NoWrap
                                }
                                TextEdit {
                                    id: valueText
                                    text: model.value
                                    color: "#cccccc"
                                    readOnly: true
                                    selectByMouse: true
                                    Layout.fillWidth: true
                                    Layout.alignment: Qt.AlignTop
                                    topPadding: 3
                                    horizontalAlignment: TextEdit.AlignLeft
                                    wrapMode: TextEdit.Wrap
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
