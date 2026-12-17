import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Supertooth

ApplicationWindow {
    width: 1200
    height: 800
    visible: true
    title: qsTr("Supertooth")
    color: "grey"

    ReceiverController {
        id: receiverController
    }

    FrameListModel {
        id: frameListModel
    }

    DeviceListModel {
        id: deviceListModel
    }

    Connections {
        target: receiverController
        function onFrameDecoded(row) {
            frameListModel.appendRow(row)
        }
        function onDevicesUpdated(rows) {
            deviceListModel.setRows(rows)
        }
        function onErrorOccurred(message) {
            console.error("Supertooth:", message)
        }
        function onDeviceFailed(message) {
            showDeviceError(message)
        }
        function onActiveInfoStatus(ok, namesOnly, message) {
            if (ok)
                console.log("Supertooth: probing:", message)
            else
                console.warn("Supertooth: probing degraded:", message)
            configView.activeInfoMessage = namesOnly
                ? qsTr("Extended info unavailable, probing names only: ") + message
                : message
            configView.activeInfoOk = ok
        }
        function onRunningChanged() {
            console.log("Supertooth: running =", receiverController.running)
            if (receiverController.running)
                deviceListModel.clear()
        }
    }

    // Back to the config page with the device selection flagged red.
    function showDeviceError(message) {
        configView.deviceErrorMessage = message
        configView.deviceError = true
        sidebar.selectedIndex = 2
        stack.currentIndex = 2
    }

    Binding {
        target: sidebar
        property: "playing"
        value: receiverController.running
    }
    Binding {
        target: sidebar
        property: "busy"
        value: receiverController.starting || receiverController.stopping
    }
    Binding {
        target: sidebar
        property: "stopping"
        value: receiverController.stopping
    }

    RowLayout {
        anchors.fill: parent
        spacing: 0

        Sidebar {
            id: sidebar
            Layout.fillHeight: true
            onItemSelected: function (index) {
                stack.currentIndex = index
            }
            onPlayPauseToggled: {
                if (receiverController.running) {
                    receiverController.stop()
                } else {
                    if (configView.deviceID === "") {
                        showDeviceError(qsTr("No device selected."))
                        return
                    }
                    configView.deviceError = false
                    var config = configView.runConfig()
                    console.log("Supertooth: starting session", JSON.stringify(config))
                    frameListModel.clear()
                    deviceListModel.clear()
                    receiverController.start(config)
                }
            }
        }

        StackLayout {
            id: stack
            Layout.fillWidth: true
            Layout.fillHeight: true
            currentIndex: sidebar.selectedIndex

            FrameListView {
                Layout.fillWidth: true
                Layout.fillHeight: true
                frameModel: frameListModel
            }
            DeviceListView {
                Layout.fillWidth: true
                Layout.fillHeight: true
                deviceModel: deviceListModel
            }
            ConfigView {
                id: configView
                Layout.fillWidth: true
                Layout.fillHeight: true
                running: receiverController.running
                hciAdapters: receiverController.hciAdapters()
                onRefreshHciAdapters: hciAdapters = receiverController.hciAdapters()
            }
        }
    }
}
