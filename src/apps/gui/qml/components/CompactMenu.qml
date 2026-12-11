import QtQuick
import QtQuick.Controls

// Dense context menu for the dark desktop UI. The Material Menu uses 48 px
// rows, a large font and a fixed width that elides longer labels; this one
// uses 24 px rows and sizes itself to its widest item so labels are never
// cut off. Populate it with Action items (they use the delegate below) and
// CompactMenu.Separator.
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
        implicitWidth: label.implicitWidth + leftPadding + rightPadding
        leftPadding: 10
        rightPadding: 16
        topPadding: 0
        bottomPadding: 0
        font: menu.font

        contentItem: Label {
            id: label
            text: item.text
            font: item.font
            color: item.enabled ? (item.highlighted ? "#ffffff" : "#cccccc") : "#666666"
            verticalAlignment: Text.AlignVCenter
            elide: Text.ElideNone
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
