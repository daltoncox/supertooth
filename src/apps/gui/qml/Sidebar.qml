import QtQuick
import QtQuick.Controls

Rectangle {
    id: sidebar

    property int selectedIndex: 2
    property bool playing: false
    // Starting or stopping: the radio is opening (a takeover / slow device
    // open) or being torn down. The button shows a spinner meanwhile; it
    // can still cancel a start, but a stop in progress cannot be undone.
    property bool busy: false
    property bool stopping: false
    signal itemSelected(int index)
    signal playPauseToggled()

    width: 64
    color: "black"

    Column {
        anchors.horizontalCenter: parent.horizontalCenter
        topPadding: 8
        spacing: 8

        // Main App Icon
        Image {
            anchors.horizontalCenter: parent.horizontalCenter
            source: "/assets/images/Flying_Supertooth_White_512@2x.png"
            width: 48
            height: 48
	    antialiasing: true
        }

        // Transport control below the app icon.
        Button {
            id: playPauseButton
            topInset: 0
            bottomInset: 0
            leftInset: 0
            rightInset: 0
            width: 48
            height: 48
            enabled: !sidebar.stopping

            Image {
                anchors.centerIn: parent
                visible: !sidebar.busy
                source: sidebar.playing ? "/assets/images/stop.svg" : "/assets/images/play.svg"
                width: 30
                height: 30
            }

            BusyIndicator {
                anchors.centerIn: parent
                visible: sidebar.busy
                running: sidebar.busy
                width: 36
                height: 36
            }

            onClicked: {
                sidebar.playPauseToggled()
            }
        }

        // View Icon Buttons
        Repeater {
            model: ListModel {
                ListElement { iconPath: "/assets/images/frame_list.svg" }
                ListElement { iconPath: "/assets/images/devices.svg" }
                ListElement { iconPath: "/assets/images/channel.svg" }
            }

            delegate: Button {
		topInset: 0
	        bottomInset: 0
        	        leftInset: 0
	        rightInset: 0
                width: 48
                height: 48
                flat: sidebar.selectedIndex !== index

                Image {
                    anchors.centerIn: parent
                    source: iconPath
                    width: 36
                    height: 36
                }

                onClicked: {
                    sidebar.selectedIndex = index
                    sidebar.itemSelected(index)
                }
            }
        }
    }

    Text {
        anchors.left: parent.left
        anchors.bottom: parent.bottom
        anchors.leftMargin: 4
        anchors.bottomMargin: 4
        color: "#aaaaaa"
        font.pixelSize: 9
        text: Qt.application.version
    }
}
