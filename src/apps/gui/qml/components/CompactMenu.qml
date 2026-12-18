import QtQuick
import QtQuick.Controls

// Dense context menu for the dark desktop UI. The Material Menu uses 48 px
// rows, a large font and a fixed width that elides longer labels; this one
// uses 24 px rows and sizes itself to its widest item so labels are never
// cut off. Populate it with Action items (they use the delegate below),
// nested CompactMenus (submenus, shown with an arrow) and
// CompactMenu.Separator. An Action's shortcut is shown right-aligned.
Menu {
    id: menu

    component Separator: MenuSeparator {
        topPadding: 3
        bottomPadding: 3
        leftPadding: 6
        rightPadding: 6
        contentItem: Rectangle {
            implicitHeight: 1
            color: "#454545"
        }
    }

    padding: 4
    font.pixelSize: 12

    // Widest item decides the width (re-evaluated when labels change).
    implicitWidth: {
        var w = 0
        for (var i = 0; i < count; i++) {
            var it = itemAt(i)
            if (it) w = Math.max(w, it.implicitWidth)
        }
        return Math.max(100, w + leftPadding + rightPadding)
    }

    delegate: MenuItem {
        id: item
        implicitHeight: 24
        implicitWidth: row.implicitWidth + leftPadding + rightPadding
        leftPadding: 10
        rightPadding: 16
        topPadding: 0
        bottomPadding: 0
        font: menu.font
        // Drawn by the content row below (the style's arrow sits on the label).
        arrow: Item {}

        // Label, then the action's shortcut and a submenu arrow when set.
        contentItem: Item {
            id: row
            readonly property string shortcutText:
                item.action && item.action.shortcut ? String(item.action.shortcut) : ""
            readonly property bool hasSub: item.subMenu !== null
            implicitHeight: label.implicitHeight
            implicitWidth: label.implicitWidth
                           + (shortcutText !== "" ? hint.implicitWidth + 24 : 0)
                           + (hasSub ? subArrow.implicitWidth + 16 : 0)

            Label {
                id: label
                anchors.left: parent.left
                anchors.verticalCenter: parent.verticalCenter
                text: item.text
                font: item.font
                color: item.enabled ? (item.highlighted ? "#ffffff" : "#cccccc") : "#666666"
                elide: Text.ElideNone
            }
            Label {
                id: hint
                visible: row.shortcutText !== ""
                anchors.right: subArrow.visible ? subArrow.left : parent.right
                anchors.rightMargin: subArrow.visible ? 16 : 0
                anchors.verticalCenter: parent.verticalCenter
                text: row.shortcutText
                font: item.font
                color: item.enabled ? "#8a8a8a" : "#555555"
            }
            Label {
                id: subArrow
                visible: row.hasSub
                anchors.right: parent.right
                anchors.verticalCenter: parent.verticalCenter
                text: "\u25B8"
                font: item.font
                color: item.enabled ? "#cccccc" : "#666666"
            }
        }
        background: Rectangle {
            radius: 2
            color: item.highlighted && item.enabled ? "#264f78" : "transparent"
        }
    }

    background: Rectangle {
        color: "#2d2d30"
        border.color: "#454545"
        radius: 3
    }
}
