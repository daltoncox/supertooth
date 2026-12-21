import QtCore
import QtQuick
import QtQuick.Controls
import QtQuick.Dialogs
import QtQuick.Layouts

import Supertooth

ApplicationWindow {
    id: mainWindow
    // Opens maximized; un-maximizing restores this size.
    width: 1200
    height: 800
    visibility: Window.Maximized
    title: qsTr("Supertooth")
    color: "grey"

    ReceiverController {
        id: receiverController
    }

    Shortcut {
        sequence: "Ctrl+Q"
        onActivated: Qt.quit()
    }

    // Save dialog for a page toolbar's Export menu. Starts in Documents,
    // then in the folder of the last export. A fresh dialog is created for
    // every export: a reused one (native/portal ones especially) keeps showing
    // the previous suggested file name instead of the new timestamped one.
    property url exportFolder: StandardPaths.writableLocation(StandardPaths.DocumentsLocation)

    Component {
        id: exportDialogComponent

        FileDialog {
            id: dlg
            // "csv", "json", or "txt-<field>" (a one-value-per-line list).
            property string format: "csv"
            readonly property bool isTxt: format.indexOf("txt-") === 0
            readonly property string suffix: isTxt ? "txt" : format
            readonly property var txtTitles: ({
                "txt-identifier": qsTr("Identifiers"), "txt-bdaddr": qsTr("BD_ADDRs"),
                "txt-lap": qsTr("LAPs"), "txt-adva": qsTr("AdvAs") })
            fileMode: FileDialog.SaveFile
            title: isTxt ? qsTr("Export %1 as TXT").arg(txtTitles[format])
                 : format === "json" ? qsTr("Export Devices as JSON")
                                     : qsTr("Export Devices as CSV")
            nameFilters: isTxt ? [qsTr("Text files (*.txt)"), qsTr("All files (*)")]
                         : format === "json"
                         ? [qsTr("JSON files (*.json)"), qsTr("All files (*)")]
                         : [qsTr("CSV files (*.csv)"), qsTr("All files (*)")]
            defaultSuffix: suffix

            onAccepted: {
                var file = selectedFile.toString()
                exportFolder = file.substring(0, file.lastIndexOf("/"))
                var err = receiverController.exportDevices(selectedFile, format)
                if (err !== "") {
                    exportErrorDialog.text = err
                    exportErrorDialog.open()
                }
                destroy()
            }
            onRejected: destroy()
        }
    }

    function openExportDialog(fmt) {
        var names = { "txt-identifier": "identifiers", "txt-bdaddr": "bdaddrs",
                      "txt-lap": "laps", "txt-adva": "advas" }
        var isTxt = fmt.indexOf("txt-") === 0
        var stamp = Qt.formatDateTime(new Date(), "yyyyMMdd-HHmmss")
        var name = "supertooth-" + (isTxt ? names[fmt] : "devices") + "-" + stamp
                   + "." + (isTxt ? "txt" : fmt)
        var dlg = exportDialogComponent.createObject(mainWindow, {
            "format": fmt,
            "currentFolder": exportFolder,
            "selectedFile": exportFolder + "/" + name })
        dlg.open()
    }

    MessageDialog {
        id: exportErrorDialog
        title: qsTr("Export failed")
        buttons: MessageDialog.Ok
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
                canExport: receiverController.canExportDevices
                onExportRequested: function (format) { openExportDialog(format) }
            }
            ConfigView {
                id: configView
                Layout.fillWidth: true
                Layout.fillHeight: true
                running: receiverController.running
                hciAdapters: receiverController.hciAdapters()
                controller: receiverController
                onRefreshHciAdapters: hciAdapters = receiverController.hciAdapters()
            }
        }
    }
}
