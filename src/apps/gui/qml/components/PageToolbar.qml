import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

// Thin strip above a page's table. It starts with an "Export" button whose
// menu offers CSV and JSON for what the page shows, then the page's
// buttons (`actions`, e.g. Columns); page items given as children (a row
// count now, filters later) sit right-aligned.
// The Ctrl+E / Ctrl+Shift+E shortcuts belong to the menu's actions and are
// live only while the page is shown, so each page can own the same keys.
Rectangle {
    id: bar

    default property alias content: slot.data
    // Page buttons, right after Export (e.g. Columns).
    property alias actions: actionSlot.data
    property bool canExport: false
    property string exportNoun: qsTr("data")
    signal exportRequested(string format)

    implicitHeight: 30
    color: "#252526"

    Rectangle {
        anchors.left: parent.left
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        height: 1
        color: "#333333"
    }

    RowLayout {
        anchors.fill: parent
        anchors.leftMargin: 6
        anchors.rightMargin: 10
        anchors.bottomMargin: 1
        spacing: 8

        ToolButton {
            id: exportButton
            Layout.fillHeight: true
            enabled: bar.canExport
            font.pixelSize: 12
            leftPadding: 10
            rightPadding: 10
            topPadding: 0
            bottomPadding: 0
            text: qsTr("Export ▾")
            contentItem: Label {
                text: exportButton.text
                font: exportButton.font
                color: exportButton.enabled ? "#cccccc" : "#666666"
                verticalAlignment: Text.AlignVCenter
                horizontalAlignment: Text.AlignHCenter
            }
            background: Rectangle {
                radius: 3
                color: exportMenu.visible || exportButton.pressed ? "#3a3a3d"
                     : exportButton.hovered && exportButton.enabled ? "#2f2f32"
                     : "transparent"
            }
            onClicked: exportMenu.popup(exportButton, 0, exportButton.height)

            // Disabled controls get no hover events, so the hint sits on a
            // HoverHandler that still sees the pointer.
            HoverHandler { id: exportHover }
            ToolTip.visible: !bar.canExport && exportHover.hovered
            ToolTip.delay: 400
            ToolTip.text: qsTr("Start a capture to export %1").arg(bar.exportNoun)
        }

        RowLayout {
            id: actionSlot
            Layout.fillHeight: true
            spacing: 2
        }

        // A nested layout is only as wide as its items allow, so this
        // takes the free space and keeps the page items on the right.
        Item { Layout.fillWidth: true }

        RowLayout {
            id: slot
            Layout.fillHeight: true
            spacing: 8
        }
    }

    CompactMenu {
        id: exportMenu

        Action {
            text: qsTr("CSV…")
            shortcut: "Ctrl+E"
            enabled: bar.canExport && bar.visible
            onTriggered: bar.exportRequested("csv")
        }
        Action {
            text: qsTr("JSON…")
            shortcut: "Ctrl+Shift+E"
            enabled: bar.canExport && bar.visible
            onTriggered: bar.exportRequested("json")
        }
    }
}
