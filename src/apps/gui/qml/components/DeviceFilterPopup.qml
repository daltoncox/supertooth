import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

// Filters for the device list: which kinds of rows to show, and an
// optional "hide devices not seen in" window. Edits the DeviceListModel's
// filter properties directly; stays open while toggling (a Menu would close
// on every click).
Popup {
    id: pop

    property var model    // DeviceListModel

    padding: 6
    focus: true
    closePolicy: Popup.CloseOnEscape | Popup.CloseOnPressOutside
    font.pixelSize: 12

    background: Rectangle {
        color: "#2d2d30"
        border.color: "#454545"
        radius: 3
    }

    component CheckRow: Rectangle {
        id: cr
        property string text
        property bool checked
        signal toggled()
        Layout.fillWidth: true
        implicitHeight: 24
        radius: 2
        color: crArea.containsMouse ? "#333337" : "transparent"
        RowLayout {
            anchors.fill: parent
            anchors.leftMargin: 6
            anchors.rightMargin: 6
            spacing: 8
            Rectangle {
                implicitWidth: 14
                implicitHeight: 14
                radius: 2
                color: cr.checked ? "#264f78" : "transparent"
                border.color: cr.checked ? "#3794ff" : "#6a6a6a"
                Label {
                    anchors.centerIn: parent
                    visible: cr.checked
                    text: "✓"
                    color: "#ffffff"
                    font.pixelSize: 10
                }
            }
            Label {
                Layout.fillWidth: true
                text: cr.text
                color: cr.checked ? "#cccccc" : "#808080"
            }
        }
        MouseArea {
            id: crArea
            anchors.fill: parent
            hoverEnabled: true
            onClicked: cr.toggled()
        }
    }

    component Heading: Label {
        color: "#8a8a8a"
        font.pixelSize: 11
        leftPadding: 6
        topPadding: 2
    }

    contentItem: ColumnLayout {
        spacing: 2

        Heading { text: qsTr("Show") }
        CheckRow {
            text: qsTr("LE advertisers")
            checked: pop.model ? pop.model.showLeAdvertisers : true
            onToggled: pop.model.showLeAdvertisers = !checked
        }
        CheckRow {
            text: qsTr("LE connections")
            checked: pop.model ? pop.model.showLeConnections : true
            onToggled: pop.model.showLeConnections = !checked
        }
        CheckRow {
            text: qsTr("BR/EDR connections")
            checked: pop.model ? pop.model.showBredrConnections : true
            onToggled: pop.model.showBredrConnections = !checked
        }
        CheckRow {
            text: qsTr("BR/EDR discoverable")
            checked: pop.model ? pop.model.showBredrDiscoverable : true
            onToggled: pop.model.showBredrDiscoverable = !checked
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            Layout.topMargin: 4
            Layout.bottomMargin: 2
            color: "#454545"
        }

        Heading { text: qsTr("Hide devices not seen in") }
        RowLayout {
            Layout.leftMargin: 6
            Layout.rightMargin: 6
            Layout.bottomMargin: 2
            spacing: 2
            Repeater {
                model: [ { label: qsTr("Off"), sec: 0 }, { label: "10 s", sec: 10 },
                         { label: "1 min", sec: 60 }, { label: "5 min", sec: 300 } ]
                delegate: Rectangle {
                    id: seg
                    required property var modelData
                    readonly property bool active:
                        (pop.model ? pop.model.staleSeconds : 0) === modelData.sec
                    implicitWidth: segLabel.implicitWidth + 16
                    implicitHeight: 22
                    radius: 3
                    color: active ? "#264f78" : segArea.containsMouse ? "#3a3a3d" : "#252526"
                    border.color: active ? "#3794ff" : "#454545"
                    Label {
                        id: segLabel
                        anchors.centerIn: parent
                        text: seg.modelData.label
                        color: seg.active ? "#ffffff" : "#cccccc"
                    }
                    MouseArea {
                        id: segArea
                        anchors.fill: parent
                        hoverEnabled: true
                        onClicked: pop.model.staleSeconds = seg.modelData.sec
                    }
                }
            }
        }

    }
}
