pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Supertooth

Rectangle {
    id: root

    // 0 = Hybrid (default), 1 = LE, 2 = BR/EDR. Mirrors BACKEND_SESSION_*.
    property int sessionTypeIndex: 0
    // BACKEND_INPUT_* of the selected radio (0 = HackRF, 2 = bladeRF,
    // 3 = BirriaSDR).
    // File replay is hidden from the GUI.
    property int inputType: 0
    property string deviceID: ""
    // Set when a start was refused (no device selected) or the selected
    // device failed to open: the Identifier box turns red, with the reason
    // as its tooltip, until the selection changes.
    property bool deviceError: false
    property string deviceErrorMessage: ""
    onDeviceIDChanged: deviceError = false
    onInputTypeChanged: deviceError = false
    // Drop LE frames whose CRC fails. Applies to LE and hybrid sessions.
    // Default on, matching the CLI's --enforce-crc default.
    property bool enforceCrc: true
    // Maximum BR/EDR access-code bit errors tolerated by the bitstream decoder.
    // 0 (default) = strict, byte-perfect access-code match.
    property int acErrors: 0
    // Recover each piconet's full clock and AFH map from its hop sequence.
    // Default on, matching the CLI's --full-clock-solving default.
    property bool fullClockSolving: true
    // LE PHYs to receive (all on by default, matching --le-phy).
    property bool le1m: true
    property bool le2m: true
    property bool leCoded: true
    readonly property int lePhys: (le1m ? 1 : 0) | (le2m ? 2 : 0) | (leCoded ? 4 : 0)
    // Active Info Collection: once a piconet central's UAP is known, ask it
    // over a local Bluetooth adapter for its name (no privileges needed)
    // and/or its LMP version, manufacturer and features (needs privileges:
    // polkit, no prompt for the supertooth group). Both off by default,
    // matching --probe-names and --probe-extended-info.
    property bool probeNames: false
    property bool probeExtended: false
    // Probe Discoverable: while no probe is due, the adapter runs an HCI
    // inquiry every discoverInterval seconds (no privileges needed); found
    // devices get the probes above too. Off by default, matching
    // --probe-discoverable / --discover-interval (default 30 s).
    property bool probeDiscoverable: false
    readonly property var discoverIntervals: [10, 30, 60, 120, 300]
    readonly property var discoverIntervalLabels: ["10 s", "30 s", "1 min", "2 min", "5 min"]
    property int discoverInterval: 30
    // Let the probes page devices only the scan found (off by default,
    // matching --page-discoverable): off, they are known from their
    // inquiry responses alone and never put in a piconet.
    property bool pageDiscoverable: false
    readonly property bool anyProbe: probeNames || probeExtended || probeDiscoverable
    // Local adapters [{devId, name, addr, up, label}] (set by Main.qml from
    // ReceiverController.hciAdapters()); hciDev is the selected devId.
    property var hciAdapters: []
    // The selection is kept by address: a USB adapter's hciN changes when
    // the kernel resets it or it is replugged.
    property string hciAddr: hciAdapters.length > 0 ? hciAdapters[0].addr : ""
    readonly property int hciDev: {
        for (var i = 0; i < hciAdapters.length; i++)
            if (hciAdapters[i].addr === hciAddr)
                return hciAdapters[i].devId
        return hciAdapters.length > 0 ? hciAdapters[0].devId : 0
    }
    // ReceiverController (set by Main.qml): its inputOwnsHci() says whether
    // an adapter is the selected receiver's own controller (a BirriaSDR
    // dongle's MediaTek hciN), which a session takes over.
    property var controller: null
    // Per hciAdapters entry: owned by the selected receiver (greyed out in
    // the adapter list, never selected, not counted as available).
    readonly property var hciOwned: {
        var out = []
        for (var i = 0; i < hciAdapters.length; i++)
            out.push(controller !== null &&
                     controller.inputOwnsHci(inputType, deviceID, hciAdapters[i].devId))
        return out
    }
    readonly property int usableHciCount: {
        var n = 0
        for (var i = 0; i < hciOwned.length; i++)
            if (!hciOwned[i])
                n++
        return n
    }
    // Last outcome of opening the adapter (shown under the switch).
    property string activeInfoMessage: ""
    property bool activeInfoOk: true
    signal refreshHciAdapters()
    // After a refresh or a receiver change, keep the selected adapter if it
    // is still there (by address) and not the receiver's own; otherwise fall
    // back to the first usable one.
    onHciOwnedChanged: {
        for (var i = 0; i < hciAdapters.length; i++)
            if (hciAdapters[i].addr === hciAddr && !hciOwned[i])
                return
        for (var j = 0; j < hciAdapters.length; j++)
            if (!hciOwned[j]) {
                hciAddr = hciAdapters[j].addr
                return
            }
        hciAddr = hciAdapters.length > 0 ? hciAdapters[0].addr : ""
    }
    // RX gains. HackRF: LNA 0,8,...,40 (default 24), VGA even 0-62
    // (default 18), AMP off by default. bladeRF: overall gain 0-60 dB
    // (default 30). BirriaSDR: raw LNA 0-5 / LPF 0-8 / DIG 0-12 codes, not
    // dB (defaults mirror RADIO_BIRRIA_*_DEFAULT in radio_common.h).
    // Only the fields for the selected inputType are used.
    // Reset to defaults on radio-type switch (see selectInputType).
    property int hackrfLna: 24
    property int hackrfVga: 18
    property bool hackrfAmp: false
    property int bladerfGain: 30
    property int birriaLna: 3
    property int birriaLpf: 6
    property int birriaDig: 0
    // Dropdown option lists for the gain boxes. LNA/AMP are small enough
    // to inline in their models below; VGA (even 0-62) and bladeRF (0-60)
    // are built once on startup.
    property var vgaOptions: []
    property var bladerfGainOptions: []
    property bool running: false

    // Device-type selector model, populated from the compiled-in live
    // radios (see RadioDeviceModel.availableInputTypes). Parallel arrays:
    // labels drive the ComboBox, values are the BACKEND_INPUT_* to store.
    property var inputTypeLabels: []
    property var inputTypeValues: []

    // Channel layout. Hybrid and BR/EDR-only sessions always capture on
    // the BR/EDR grid: numChannels = BR/EDR channels (even, 2..maxBredr),
    // window = numChannels MHz, LO at a half-MHz frequency (e.g. 2411.5).
    // LE-only sessions capture on the LE grid: numChannels = LE channels
    // to capture (2..maxBle) from bottomLeIndex, window =
    // numChannels*2 MHz, LO at a whole-MHz frequency.
    // ConfigView is the single source of truth — all writes (spectrum
    // drags) go through setWindowBredr/setWindowBle so clamping is
    // applied uniformly.
    property int bottomChannel: 0       // BR/EDR channel index (hybrid/BR/EDR)
    property int bottomLeIndex: 0       // LE RF channel index (LE-only)
    property int numChannels: 20
    // Per-radio ceilings: the CLI default window is the widest the radio
    // sustains (bladeRF > HackRF). Refreshed on device-type switch.
    property int maxBredrChannels: 20
    property int maxBleChannels: 10
    // Valid window counts per grid, ascending — the same lane-split set
    // the CLI enforces (not every even count stages: e.g. 22 has no lane
    // split). Drag/resize counts snap down into these. Refreshed on
    // device-type switch.
    property var supportedBredrCounts: []
    property var supportedBleCounts: []
    readonly property int windowMaxChannels: bleLocked ? maxBleChannels : maxBredrChannels

    readonly property bool bleLocked: sessionTypeIndex === 1

    // Derived helpers shared with the spectrum + summary labels.
    readonly property real windowLeftMhz: bleLocked ? 2401 + 2 * bottomLeIndex
                                                     : 2401.5 + bottomChannel
    // Capture-window width in MHz: numChannels for the BR/EDR grid (1 MHz
    // per channel), numChannels*2 for the LE grid (2 MHz per channel).
    readonly property real windowMhz: bleLocked ? numChannels * 2
                                                 : numChannels
    // The LO and sample rate the session will tune (from the core).
    readonly property var tune: radioDeviceModel.tuneFor(bleLocked,
                                                         bleLocked ? bottomLeIndex : bottomChannel,
                                                         numChannels)
    readonly property real sampleRateHz: tune.rateHz !== undefined ? tune.rateHz : 0
    readonly property real loFreqHz: tune.loHz !== undefined ? tune.loHz : 0

    // ---- Channel ranges covered by the window ------------------------------
    // LE: when LE-locked the window is exactly numChannels LE channels
    // wide from bottomLeIndex; when BR/EDR-locked the edges never land on
    // LE centers so the window spans ceil(numChannels/2) LE channels --
    // the ceil covers 79 ("all", odd full-band sentinel: all 40 LE
    // channels), even counts are unaffected.
    readonly property int leFirstRf: bleLocked ? bottomLeIndex
                                                 : Math.max(0, Math.ceil((bottomChannel - 0.5) / 2))
    readonly property int leLastRf: bleLocked ? bottomLeIndex + numChannels - 1
                                                : Math.min(39, leFirstRf + Math.ceil(numChannels / 2) - 1)
    // BR/EDR: native range when BR/EDR-locked; when LE-locked, the
    // channels whose centers fall strictly inside the window (channels
    // centered exactly on an edge are half out of band).
    readonly property int brFirstCh: bleLocked ? Math.min(78, bottomLeIndex * 2)
                                                : bottomChannel
    readonly property int brLastCh: bleLocked ? Math.min(78, bottomLeIndex * 2 + windowMhz - 2)
                                               : bottomChannel + numChannels - 1

    function rfToLeLabel(rf) {
        return String(radioDeviceModel.leChannelForRf(rf))
    }

    readonly property string brRangeText: brFirstCh === brLastCh
                                          ? String(brFirstCh)
                                          : brFirstCh + "–" + brLastCh
    readonly property string leRangeText: leFirstRf === leLastRf
                                          ? rfToLeLabel(leFirstRf)
                                          : rfToLeLabel(leFirstRf) + "–" + rfToLeLabel(leLastRf)

    readonly property string captureSummary: numChannels + " ch · BR " + brRangeText
                                              + " · LE " + leRangeText
                                              + " · " + (sampleRateHz / 1e6) + " Msps"
                                              + " · LO " + (loFreqHz / 1e6) + " MHz"

    // ---- Session config ----------------------------------------------------
    // True when an LE advertising channel (RF 0, 12 or 39) lies inside the
    // window; hybrid sessions only decode LE when one does.
    readonly property bool advChannelInWindow:
        (leFirstRf <= 0 && leLastRf >= 0) ||
        (leFirstRf <= 12 && leLastRf >= 12) ||
        (leFirstRf <= 39 && leLastRf >= 39)

    // ReceiverController.start() config (keys documented in
    // receiver_controller.h). The window is in the session's native units:
    // LE RF channels for LE sessions, BR/EDR channels otherwise.
    function runConfig() {
        var isBle = sessionTypeIndex === 1
        return {
            inputType: inputType,
            deviceId: deviceID,
            sessionType: sessionTypeIndex,
            channelCount: numChannels,
            bottomChannel: isBle ? bottomLeIndex : bottomChannel,
            enableLe: advChannelInWindow,
            enforceCrc: enforceCrc,
            acErrors: acErrors,
            fullClockSolving: fullClockSolving,
            lePhys: lePhys,
            probeNames: probeNames && usableHciCount > 0,
            probeExtended: probeExtended && usableHciCount > 0,
            probeDiscoverable: probeDiscoverable && usableHciCount > 0,
            discoverInterval: discoverInterval,
            pageDiscoverable: pageDiscoverable && probeDiscoverable &&
                                 (probeNames || probeExtended),
            hciDev: hciDev,
            hciAddr: hciAddr,
            hackrfLna: hackrfLna,
            hackrfVga: hackrfVga,
            hackrfAmp: hackrfAmp,
            bladerfGain: bladerfGain,
            birriaLna: birriaLna,
            birriaLpf: birriaLpf,
            birriaDig: birriaDig
        }
    }

    // ---- Window clamping (mirrors the CLI window validation) ------------
    // Counts snap down into the supported lane-split set so the window the
    // user sees is the window the session actually tunes — the same set
    // the CLI accepts (see backend_supported_counts).
    function snapToList(c, list) {
        c = Math.round(c)
        var best = -1
        for (var i = 0; i < list.length; i++) {
            if (list[i] <= c)
                best = list[i]
            else
                break
        }
        return best >= 0 ? best : (list.length > 0 ? list[0] : c)
    }
    function clampCount(c) {
        if (bleLocked) {
            if (supportedBleCounts.length > 0)
                return Math.max(2, snapToList(c, supportedBleCounts))
            c = Math.round(c)
            return Math.max(2, Math.min(maxBleChannels, c))
        }
        if (supportedBredrCounts.length > 0)
            return snapToList(c, supportedBredrCounts)
        // No list yet (model not populated): even-clamp like the CLI, but
        // preserve 79 ("all": full 0..78 band) when the radio can take it.
        if (Math.round(c) >= 79 && maxBredrChannels >= 79)
            return 79
        c = Math.round(c / 2) * 2
        return Math.max(2, Math.min(maxBredrChannels, c))
    }
    function setWindowBredr(bottom, count) {
        var c = clampCount(count)
        var b = Math.max(0, Math.min(78 - (c - 1), bottom))
        if (c !== numChannels) numChannels = c
        if (b !== bottomChannel) bottomChannel = b
    }
    function setWindowBle(kBottom, count) {
        var c = clampCount(count)
        var k = Math.max(0, Math.min(40 - c, kBottom))
        if (c !== numChannels) numChannels = c
        if (k !== bottomLeIndex) bottomLeIndex = k
    }

    // ---- Device selection -------------------------------------------------
    RadioDeviceModel {
        id: radioDeviceModel
    }

    function updateDeviceCounts() {
        maxBredrChannels = radioDeviceModel.defaultBredrCount(root.inputType)
        maxBleChannels = radioDeviceModel.defaultBleCount(root.inputType)
        supportedBredrCounts = radioDeviceModel.supportedBredrCounts(root.inputType)
        supportedBleCounts = radioDeviceModel.supportedBleCounts(root.inputType)
    }

    function resetWindowToDefaults() {
        if (root.bleLocked)
            setWindowBle(0, radioDeviceModel.defaultBleCount(root.inputType))
        else
            setWindowBredr(0, radioDeviceModel.defaultBredrCount(root.inputType))
    }

    function refreshDevices() {
        var previousId = deviceIdSelector.currentText
        radioDeviceModel.refresh(root.inputType, true)
        var idx = radioDeviceModel.indexFromIdentifier(previousId)
        if (idx >= 0) {
            deviceIdSelector.currentIndex = idx
            root.deviceID = previousId
        } else if (radioDeviceModel.rowCount() > 0) {
            deviceIdSelector.currentIndex = 0
            root.deviceID = deviceIdSelector.currentText
        } else {
            deviceIdSelector.currentIndex = -1
            root.deviceID = ""
        }
    }

    // First compiled-in radio type with a device plugged in, or -1. Leaves
    // the model holding the last type probed; callers refresh after.
    function firstInputTypeWithDevice() {
        for (var i = 0; i < root.inputTypeValues.length; i++) {
            radioDeviceModel.refresh(root.inputTypeValues[i], true)
            if (radioDeviceModel.rowCount() > 0)
                return root.inputTypeValues[i]
        }
        return -1
    }

    // Refresh button: re-enumerate the selected type; if nothing of that
    // type is plugged in, switch to the first type that has a device.
    function refreshOrSwitchDevices() {
        refreshDevices()
        if (root.deviceID !== "")
            return
        var found = firstInputTypeWithDevice()
        if (found >= 0)
            selectInputType(found)
        else
            refreshDevices()
    }

    function selectInputType(value) {
        var idx = root.inputTypeValues.indexOf(value)
        if (idx >= 0)
            inputTypeSelector.currentIndex = idx
        if (value === root.inputType) {
            refreshDevices()
            return
        }
        root.inputType = value
        resetGainsToDefaults()
        updateDeviceCounts()
        resetWindowToDefaults()
        refreshDevices()
    }

    function resetGainsToDefaults() {
        root.hackrfLna = 24
        root.hackrfVga = 18
        root.hackrfAmp = false
        root.bladerfGain = 30
        root.birriaLna = 3
        root.birriaLpf = 6
        root.birriaDig = 0
    }

    Component.onCompleted: {
        var vga = []
        for (var v = 0; v <= 62; v += 2)
            vga.push(v)
        root.vgaOptions = vga
        var gains = []
        for (var g = 0; g <= 60; g++)
            gains.push(g)
        root.bladerfGainOptions = gains
        var inputs = radioDeviceModel.availableInputTypes()
        var labels = []
        var values = []
        for (var i = 0; i < inputs.length; i++) {
            labels.push(inputs[i].label)
            values.push(inputs[i].inputType)
        }
        root.inputTypeLabels = labels
        root.inputTypeValues = values
        // Open on whatever is plugged in: the first radio type that has a
        // device (its first device gets selected by refreshDevices()).
        var initial = firstInputTypeWithDevice()
        if (initial < 0 && values.length > 0)
            initial = values[0]
        if (initial >= 0) {
            root.inputType = initial
            inputTypeSelector.currentIndex = values.indexOf(initial)
        }
        updateDeviceCounts()
        resetWindowToDefaults()
        refreshDevices()
    }

    // Re-align the window on session-type switch: reset to the new grid's
    // device-specific defaults.
    onBleLockedChanged: {
        resetWindowToDefaults()
    }

    color: "#1e1e1e"

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 12
        spacing: 8

        // Tuner / spectrum strip. Full 2402-2480 MHz band: LE channels on
        // top (advertising 37/38/39 highlighted), BR/EDR channels below,
        // with a draggable capture window. The zone split follows the
        // session type: hybrid 50/50, LE all-LE, BR/EDR all-BR/EDR.
        ChannelSpectrum {
            id: spectrum
            Layout.fillWidth: true
            Layout.preferredHeight: 170
            sessionTypeIndex: root.sessionTypeIndex
            bottomChannel: root.bottomChannel
            bottomLeIndex: root.bottomLeIndex
            bleLocked: root.bleLocked
            numChannels: root.numChannels
            maxChannels: root.windowMaxChannels
            validCounts: root.bleLocked ? root.supportedBleCounts : root.supportedBredrCounts
            running: root.running
            brRangeText: root.brRangeText
            leRangeText: root.leRangeText

            onWindowEdited: function (bottom, count, leGrid) {
                if (leGrid)
                    root.setWindowBle(bottom, count)
                else
                    root.setWindowBredr(bottom, count)
            }
        }

        Label {
            text: root.captureSummary
            color: "#858585"
            font.family: "Google Sans Code"
            font.pixelSize: 11
            Layout.fillWidth: true
            horizontalAlignment: Text.AlignHCenter
        }

        // ---- Center bar: session + device selection ----------------------
        // Top margin leaves headroom for the floating box labels, which
        // paint just above the row (see LabeledComboBox).
        RowLayout {
            Layout.fillWidth: true
            Layout.topMargin: 6
            spacing: 12

            LabeledComboBox {
                id: sessionTypeSelector
                enabled: !root.running
                Layout.preferredWidth: 120
                label: qsTr("Mode")
                model: ["Hybrid", "LE", "BR/EDR"]
                currentIndex: root.sessionTypeIndex

                onActivated: function (index) {
                    root.sessionTypeIndex = index
                }
            }

            LabeledComboBox {
                id: inputTypeSelector
                enabled: !root.running && root.inputTypeValues.length > 0
                Layout.preferredWidth: 150
                label: qsTr("Device")
                model: root.inputTypeLabels

                onActivated: function (index) {
                    root.selectInputType(root.inputTypeValues[index])
                }
            }

            LabeledComboBox {
                id: deviceIdSelector
                enabled: !root.running
                Layout.fillWidth: true
                Layout.minimumWidth: 140
                label: qsTr("Identifier")

                model: radioDeviceModel
                textRole: "display"
                error: root.deviceError
                errorText: root.deviceErrorMessage

                onActivated: function (index) {
                    root.deviceID = deviceIdSelector.currentText
                }
            }

            // ---- RX gains (right side, before refresh) -------------------
            // HackRF: LNA/VGA/AMP dropdowns. bladeRF: single gain dropdown.
            // Each label floats on its box's top border (LabeledComboBox).
            // Only the active radio's controls are visible; the device
            // selector above holds Layout.fillWidth so it shrinks to fit.
            RowLayout {
                spacing: 4
                visible: root.inputType === 0

                LabeledComboBox {
                    id: lnaGain
                    enabled: !root.running
                    Layout.preferredWidth: 88
                    label: qsTr("LNA")
                    model: [0, 8, 16, 24, 32, 40]
                    currentIndex: model.indexOf(root.hackrfLna)

                    onActivated: function (index) {
                        root.hackrfLna = lnaGain.model[index]
                    }
                }
                LabeledComboBox {
                    id: vgaGain
                    enabled: !root.running
                    Layout.preferredWidth: 88
                    label: qsTr("VGA")
                    model: root.vgaOptions
                    currentIndex: model.indexOf(root.hackrfVga)

                    onActivated: function (index) {
                        root.hackrfVga = vgaGain.model[index]
                    }
                }
                LabeledComboBox {
                    id: ampGain
                    enabled: !root.running
                    Layout.preferredWidth: 100
                    label: qsTr("AMP")
                    model: ["Off", "On"]
                    currentIndex: root.hackrfAmp ? 1 : 0

                    onActivated: function (index) {
                        root.hackrfAmp = (index === 1)
                    }
                }
            }

            RowLayout {
                spacing: 4
                visible: root.inputType === 2

                LabeledComboBox {
                    id: bladerfGainBox
                    enabled: !root.running
                    Layout.preferredWidth: 88
                    label: qsTr("Gain")
                    model: root.bladerfGainOptions
                    currentIndex: model.indexOf(root.bladerfGain)

                    onActivated: function (index) {
                        root.bladerfGain = bladerfGainBox.model[index]
                    }
                }
            }

            // BirriaSDR: raw gain codes. Starting a session takes the
            // dongle's Wi-Fi/Bluetooth away until Stop (polkit; no password
            // for the supertooth group; the first takeover can take ~10 s).
            RowLayout {
                spacing: 4
                visible: root.inputType === 3

                LabeledComboBox {
                    id: birriaLnaBox
                    enabled: !root.running
                    Layout.preferredWidth: 72
                    label: qsTr("LNA")
                    model: [0, 1, 2, 3, 4, 5]
                    currentIndex: model.indexOf(root.birriaLna)

                    onActivated: function (index) {
                        root.birriaLna = birriaLnaBox.model[index]
                    }
                }
                LabeledComboBox {
                    id: birriaLpfBox
                    enabled: !root.running
                    Layout.preferredWidth: 72
                    label: qsTr("LPF")
                    model: [0, 1, 2, 3, 4, 5, 6, 7, 8]
                    currentIndex: model.indexOf(root.birriaLpf)

                    onActivated: function (index) {
                        root.birriaLpf = birriaLpfBox.model[index]
                    }
                }
                LabeledComboBox {
                    id: birriaDigBox
                    enabled: !root.running
                    Layout.preferredWidth: 72
                    label: qsTr("DIG")
                    model: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12]
                    currentIndex: model.indexOf(root.birriaDig)

                    onActivated: function (index) {
                        root.birriaDig = birriaDigBox.model[index]
                    }
                }
            }

            Button {
                id: refreshButton
                topInset: 0
                bottomInset: 0
                leftInset: 0
                rightInset: 0

                enabled: !root.running
                Layout.preferredWidth: 40
                Layout.preferredHeight: 40

                Image {
                    source: "/assets/images/refresh.svg"
                    anchors.centerIn: parent
                    width: 24
                    height: 24
                    opacity: refreshButton.enabled ? 1.0 : 0.4
                }

                onClicked: {
                    root.refreshOrSwitchDevices()
                }
            }
        }

        // ---- Protocol-specific settings ----------------------------------
        RowLayout {
            Layout.fillWidth: true
            spacing: 12

            // BR/EDR panel (left). Both panels share the taller column's
            // height so the boxes always match.
            Item {
                Layout.fillWidth: true
                Layout.preferredHeight: Math.max(bredrCol.implicitHeight, leCol.implicitHeight) + 16

                Rectangle {
                    anchors.fill: parent
                    color: "#252525"
                }

                ColumnLayout {
                    id: bredrCol
                    anchors.fill: parent
                    anchors.margins: 8
                    spacing: 6

                    Label {
                        text: qsTr("BR/EDR")
                        color: "#cccccc"
                        font.bold: true
                    }

                    Label {
                        text: qsTr("Access-Code Errors")
                        color: "#cccccc"
                    }

                    SpinBox {
                        id: acErrorsSpin
                        enabled: !root.running && root.sessionTypeIndex !== 1
                        from: 0
                        to: 8
                        stepSize: 1
                        value: root.acErrors

                        onValueChanged: root.acErrors = value
                    }

                    Label {
                        text: qsTr("Full Clock Solving")
                        color: "#cccccc"
                    }

                    Switch {
                        id: fullClockSwitch
                        enabled: !root.running && root.sessionTypeIndex !== 1
                        checked: root.fullClockSolving
                        text: checked ? qsTr("On") : qsTr("Off")

                        onToggled: root.fullClockSolving = checked
                    }

                    Label {
                        text: qsTr("Probe Device Names")
                        color: "#cccccc"
                    }

                    Switch {
                        id: probeNamesSwitch
                        enabled: !root.running && root.sessionTypeIndex !== 1 &&
                                 root.usableHciCount > 0
                        checked: root.probeNames
                        text: checked ? qsTr("On") : qsTr("Off")

                        onToggled: {
                            root.probeNames = checked
                            if (checked)
                                root.refreshHciAdapters()
                        }
                    }

                    Label {
                        text: qsTr("Probe Extended Info")
                        color: "#cccccc"
                    }

                    Switch {
                        id: probeExtendedSwitch
                        enabled: !root.running && root.sessionTypeIndex !== 1 &&
                                 root.usableHciCount > 0
                        checked: root.probeExtended
                        text: checked ? qsTr("On") : qsTr("Off")

                        onToggled: {
                            root.probeExtended = checked
                            if (checked)
                                root.refreshHciAdapters()
                        }
                    }

                    Label {
                        text: qsTr("Probe Discoverable")
                        color: "#cccccc"
                    }

                    RowLayout {
                        Layout.fillWidth: true
                        spacing: 6

                        Switch {
                            id: probeDiscoverableSwitch
                            enabled: !root.running && root.sessionTypeIndex !== 1 &&
                                     root.usableHciCount > 0
                            checked: root.probeDiscoverable
                            text: checked ? qsTr("On") : qsTr("Off")
                            ToolTip.visible: hovered
                            ToolTip.text: qsTr("While no probe is due, scan for discoverable "
                                               + "devices (HCI inquiry, 10.24 s per scan)")

                            onToggled: {
                                root.probeDiscoverable = checked
                                if (checked)
                                    root.refreshHciAdapters()
                            }
                        }

                        LabeledComboBox {
                            id: discoverIntervalCombo
                            Layout.preferredWidth: 120
                            label: qsTr("Scan every")
                            labelFill: "#252526"
                            enabled: !root.running && root.probeDiscoverable &&
                                     root.sessionTypeIndex !== 1
                            model: root.discoverIntervalLabels
                            currentIndex: Math.max(0, root.discoverIntervals.indexOf(root.discoverInterval))

                            onActivated: function (index) {
                                root.discoverInterval = root.discoverIntervals[index]
                            }
                        }

                        Item { Layout.fillWidth: true }
                    }

                    Label {
                        text: qsTr("Page Discoverable Devices")
                        color: "#cccccc"
                    }

                    Switch {
                        id: pageDiscoverableSwitch
                        enabled: !root.running && root.sessionTypeIndex !== 1 &&
                                 root.probeDiscoverable &&
                                 (root.probeNames || root.probeExtended)
                        checked: root.pageDiscoverable
                        text: checked ? qsTr("On") : qsTr("Off")
                        ToolTip.visible: hovered
                        ToolTip.text: qsTr("Let the name / extended info probes page devices "
                                           + "the scan finds. Off: they are known only from "
                                           + "their inquiry responses (name, class, RSSI) and "
                                           + "never paged, so never put in a piconet, until "
                                           + "the SDR tracks a piconet of their own")

                        onToggled: root.pageDiscoverable = checked
                    }

                    // Adapter selector + refresh (re-enumerates hciN, e.g.
                    // after plugging in a dongle), like the SDR device row.
                    RowLayout {
                        Layout.fillWidth: true
                        Layout.topMargin: 6
                        spacing: 6

                        LabeledComboBox {
                            id: hciCombo
                            Layout.fillWidth: true
                            label: qsTr("Bluetooth Adapter")
                            labelFill: "#252526"
                            visible: root.hciAdapters.length > 0
                            enabled: !root.running && root.anyProbe &&
                                     root.sessionTypeIndex !== 1
                            model: root.hciAdapters
                            textRole: "label"
                            valueRole: "addr"
                            currentIndex: {
                                for (var i = 0; i < root.hciAdapters.length; i++)
                                    if (root.hciAdapters[i].addr === root.hciAddr)
                                        return i
                                return 0
                            }

                            // The receiver's own adapter (BirriaSDR's MediaTek
                            // hciN) is listed but greyed out: the session
                            // takes it over.
                            delegate: MenuItem {
                                required property int index
                                readonly property bool owned: root.hciOwned[index] === true
                                width: ListView.view ? ListView.view.width : implicitWidth
                                text: root.hciAdapters[index].label +
                                      (owned ? qsTr(" - used by the receiver") : "")
                                enabled: !owned
                                highlighted: hciCombo.highlightedIndex === index
                            }

                            onActivated: function (index) {
                                if (root.hciOwned[index])
                                    return
                                root.hciAddr = root.hciAdapters[index].addr
                            }
                        }

                        Label {
                            Layout.fillWidth: true
                            visible: root.hciAdapters.length === 0
                            text: qsTr("No Bluetooth adapter found")
                            color: "#9d9d9d"
                            font.pixelSize: 11
                        }

                        Button {
                            id: hciRefreshButton
                            topInset: 0
                            bottomInset: 0
                            leftInset: 0
                            rightInset: 0
                            enabled: !root.running
                            Layout.preferredWidth: 40
                            Layout.preferredHeight: 40
                            ToolTip.visible: hovered
                            ToolTip.text: qsTr("Refresh Bluetooth adapters")

                            Image {
                                source: "/assets/images/refresh.svg"
                                anchors.centerIn: parent
                                width: 24
                                height: 24
                                opacity: hciRefreshButton.enabled ? 1.0 : 0.4
                            }

                            onClicked: root.refreshHciAdapters()
                        }
                    }

                    Label {
                        Layout.fillWidth: true
                        visible: root.anyProbe && root.activeInfoMessage !== ""
                        text: root.activeInfoMessage
                        color: root.activeInfoOk ? "#9d9d9d" : "#e0a040"
                        font.pixelSize: 11
                        wrapMode: Text.Wrap
                    }

                    // Takes the leftover height so the controls stay packed
                    // at the top when the other panel is taller.
                    Item { Layout.fillHeight: true }
                }

                Rectangle {
                    id: bredrDim
                    anchors.fill: parent
                    color: "black"
                    opacity: 0.6
                    visible: root.sessionTypeIndex === 1
                }
                MouseArea {
                    anchors.fill: parent
                    enabled: bredrDim.visible
                    onPressed: function (mouse) { mouse.accepted = true }
                }
            }

            // LE panel (right). Height matches the BR/EDR panel (see above).
            Item {
                Layout.fillWidth: true
                Layout.preferredHeight: Math.max(bredrCol.implicitHeight, leCol.implicitHeight) + 16

                Rectangle {
                    anchors.fill: parent
                    color: "#252525"
                }

                ColumnLayout {
                    id: leCol
                    anchors.fill: parent
                    anchors.margins: 8
                    spacing: 6

                    Label {
                        text: qsTr("LE")
                        color: "#cccccc"
                        font.bold: true
                    }

                    Label {
                        text: qsTr("CRC Enforcement")
                        color: "#cccccc"
                    }

                    Switch {
                        id: enforceCrcSwitch
                        enabled: !root.running && root.sessionTypeIndex !== 2
                        checked: root.enforceCrc
                        text: checked ? qsTr("On") : qsTr("Off")

                        onToggled: root.enforceCrc = checked
                    }

                    Label {
                        text: qsTr("PHYs")
                        color: "#cccccc"
                    }

                    RowLayout {
                        spacing: 4
                        enabled: !root.running && root.sessionTypeIndex !== 2

                        // At least one PHY stays on: unchecking the last
                        // one is refused.
                        CheckBox {
                            text: qsTr("1M")
                            checked: root.le1m
                            onToggled: {
                                if (!checked && !root.le2m && !root.leCoded)
                                    checked = true
                                root.le1m = checked
                            }
                        }
                        CheckBox {
                            text: qsTr("2M")
                            checked: root.le2m
                            onToggled: {
                                if (!checked && !root.le1m && !root.leCoded)
                                    checked = true
                                root.le2m = checked
                            }
                        }
                        CheckBox {
                            text: qsTr("Coded")
                            checked: root.leCoded
                            onToggled: {
                                if (!checked && !root.le1m && !root.le2m)
                                    checked = true
                                root.leCoded = checked
                            }
                        }
                    }

                    // Takes the leftover height so the controls stay packed
                    // at the top when the other panel is taller.
                    Item { Layout.fillHeight: true }
                }

                Rectangle {
                    id: leDim
                    anchors.fill: parent
                    color: "black"
                    opacity: 0.6
                    visible: root.sessionTypeIndex === 2
                }
                MouseArea {
                    anchors.fill: parent
                    enabled: leDim.visible
                    onPressed: function (mouse) { mouse.accepted = true }
                }
            }
        }

        Item {
            Layout.fillWidth: true
            Layout.fillHeight: true
        }
    }
}
