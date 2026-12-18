import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

// Column chooser for a table: one row per available column with a
// checkbox (shown or hidden) and a grip to drag it to a new position, plus
// "Reset to default". It edits `layoutModel` in place
// (a ListModel of {role, title, shown, width}, in display order) and emits
// layoutEdited() after each change; the table rebuilds its columns from
// it. The last shown column cannot be hidden.
Popup {
    id: mgr

    property ListModel layoutModel
    signal layoutEdited()
    signal resetRequested()

    padding: 6
    focus: true
    closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
    font.pixelSize: 12

    background: Rectangle {
        color: "#2d2d30"
        border.color: "#454545"
        radius: 3
    }

    function shownCount() {
        var n = 0
        if (layoutModel)
            for (var i = 0; i < layoutModel.count; i++)
                if (layoutModel.get(i).shown) n++
        return n
    }
    // Re-evaluated on every edit (bindings below read it).
    property int shown: 0
    function refresh() { shown = shownCount() }
    onOpened: refresh()

    // Drag state: the row being dragged and the gap it would drop into
    // (0..count, before row `dropGap`). Nothing moves until release.
    property int dragFrom: -1
    property int dropGap: -1
    property string dragTitle: ""
    property real dragY: 0

    function finishDrag() {
        var from = dragFrom, gap = dropGap
        dragFrom = -1
        dropGap = -1
        if (from < 0 || gap < 0) return
        moveRow(from, gap > from ? gap - 1 : gap)
    }

    function moveRow(from, to) {
        if (to < 0 || to >= layoutModel.count || to === from) return
        layoutModel.move(from, to, 1)
        layoutEdited()
    }

    contentItem: ColumnLayout {
        spacing: 4

        Label {
            text: qsTr("Columns")
            font.bold: true
            color: "#cccccc"
            leftPadding: 4
        }

        ListView {
            id: list
            Layout.preferredWidth: 210
            Layout.preferredHeight: Math.min(contentHeight, 440)
            clip: true
            boundsBehavior: Flickable.StopAtBounds
            model: mgr.layoutModel
            ScrollBar.vertical: ScrollBar { policy: ScrollBar.AsNeeded }

            // Where the dragged row will land.
            Rectangle {
                parent: list.contentItem
                visible: mgr.dragFrom >= 0 && mgr.dropGap >= 0
                         && mgr.dropGap !== mgr.dragFrom && mgr.dropGap !== mgr.dragFrom + 1
                x: 2
                width: list.width - 4
                height: 2
                radius: 1
                y: mgr.dropGap * 24 - 1
                z: 10
                color: "#3794ff"
            }
            // The dragged row's name follows the pointer.
            Rectangle {
                parent: list.contentItem
                visible: mgr.dragFrom >= 0
                x: 22
                y: mgr.dragY - height / 2
                z: 11
                width: ghostLabel.implicitWidth + 16
                height: 20
                radius: 3
                color: "#264f78"
                border.color: "#3794ff"
                opacity: 0.9
                Label {
                    id: ghostLabel
                    anchors.centerIn: parent
                    text: mgr.dragTitle
                    color: "#ffffff"
                    font.pixelSize: 12
                }
            }

            delegate: Rectangle {
                id: row
                required property int index
                required property string title
                required property bool shown
                width: ListView.view.width
                height: 24
                radius: 2
                color: rowHover.hovered && mgr.dragFrom < 0 ? "#333337" : "transparent"
                opacity: mgr.dragFrom === index ? 0.4 : 1.0
                HoverHandler { id: rowHover }

                RowLayout {
                    anchors.fill: parent
                    anchors.leftMargin: 2
                    anchors.rightMargin: 4
                    spacing: 6

                    // Drag grip: dragging shows where the row would land;
                    // the column moves once, on release.
                    Label {
                        text: "≡"
                        color: "#8a8a8a"
                        font.pixelSize: 14
                        Layout.preferredWidth: 14
                        horizontalAlignment: Text.AlignHCenter
                        MouseArea {
                            id: grip
                            anchors.fill: parent
                            anchors.margins: -4
                            cursorShape: pressed ? Qt.ClosedHandCursor : Qt.OpenHandCursor
                            preventStealing: true
                            onPressed: function (mouse) {
                                mgr.dragFrom = row.index
                                mgr.dragTitle = row.title
                                mgr.dropGap = row.index
                                mgr.dragY = mapToItem(list.contentItem, mouse.x, mouse.y).y
                            }
                            onPositionChanged: function (mouse) {
                                var p = mapToItem(list.contentItem, mouse.x, mouse.y)
                                var n = mgr.layoutModel.count
                                mgr.dragY = Math.max(0, Math.min(p.y, n * 24))
                                mgr.dropGap = Math.max(0, Math.min(n, Math.round(p.y / 24)))
                                // Scroll when dragging past the visible edge.
                                var vy = p.y - list.contentY
                                var maxY = Math.max(0, list.contentHeight - list.height)
                                if (vy < 12) list.contentY = Math.max(0, list.contentY - 6)
                                else if (vy > list.height - 12) list.contentY = Math.min(maxY, list.contentY + 6)
                            }
                            onReleased: mgr.finishDrag()
                            onCanceled: { mgr.dragFrom = -1; mgr.dropGap = -1 }
                        }
                    }

                    // Checkbox (compact; Material's is 48 px).
                    Rectangle {
                        id: box
                        readonly property bool locked: row.shown && mgr.shown <= 1
                        implicitWidth: 14
                        implicitHeight: 14
                        radius: 2
                        color: row.shown ? "#264f78" : "transparent"
                        border.color: row.shown ? "#3794ff" : "#6a6a6a"
                        opacity: locked ? 0.5 : 1.0
                        Label {
                            anchors.centerIn: parent
                            visible: row.shown
                            text: "✓"
                            color: "#ffffff"
                            font.pixelSize: 10
                        }
                    }
                    Label {
                        Layout.fillWidth: true
                        text: row.title
                        color: row.shown ? "#cccccc" : "#808080"
                        elide: Text.ElideRight
                        // Clicking the box or the name toggles the column.
                        MouseArea {
                            x: box.x - parent.x - 4
                            width: parent.width + (parent.x - box.x) + 4
                            height: parent.height
                            onClicked: {
                                if (box.locked) return
                                mgr.layoutModel.setProperty(row.index, "shown", !row.shown)
                                mgr.refresh()
                                mgr.layoutEdited()
                            }
                        }
                    }
                }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            color: "#454545"
        }

        Label {
            id: resetLink
            text: qsTr("Reset to default")
            color: resetArea.containsMouse ? "#ffffff" : "#3794ff"
            leftPadding: 4
            topPadding: 2
            bottomPadding: 2
            MouseArea {
                id: resetArea
                anchors.fill: parent
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: {
                    mgr.resetRequested()
                    mgr.refresh()
                }
            }
        }
    }
}
