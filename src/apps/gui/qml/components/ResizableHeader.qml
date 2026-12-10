import QtQuick
import QtQuick.Controls

// Table header shared by the frame and device lists: one bold label per
// entry of `columnModel` (a ListModel with title, width, hAlign and optional
// role), drag-to-resize column boundaries, and an optional sort indicator.
// The last column fills whatever is left of tableWidth. A clean click (not
// on a boundary, no drag) emits columnClicked(index).
Rectangle {
    id: header

    property ListModel columnModel
    property real tableWidth: 0
    property int minColWidth: 20
    property int handleHit: 6
    // Column role currently sorted on ("" = none) and its direction.
    property string sortRole: ""
    property bool sortAscending: true

    signal columnClicked(int index)

    implicitHeight: 24
    color: "#2d2d2d"
    clip: true

    function colWidth(i) {
        if (i === columnModel.count - 1) {
            var s = 0
            for (var k = 0; k < columnModel.count - 1; k++)
                s += columnModel.get(k).width
            return Math.max(minColWidth, tableWidth - s)
        }
        return columnModel.get(i).width
    }

    function colX(i) {
        var x = 0
        for (var k = 0; k < i; k++)
            x += colWidth(k)
        return x
    }

    // Column index under header x (last column when past the end).
    function columnAt(mx) {
        var x = 0
        for (var i = 0; i < columnModel.count; i++) {
            x += colWidth(i)
            if (mx < x) return i
        }
        return columnModel.count > 0 ? columnModel.count - 1 : -1
    }

    property int resizeIndex: -1
    property real startX: 0
    property var startWidths: []

    function boundaryX(i) {
        return colX(i) + colWidth(i)
    }

    function nearBoundary(mx) {
        for (var i = 0; i < columnModel.count - 1; i++)
            if (Math.abs(mx - boundaryX(i)) < handleHit) return true
        return false
    }

    function beginResize(mx) {
        var best = -1, bestDist = handleHit
        for (var i = 0; i < columnModel.count - 1; i++) {
            var d = Math.abs(mx - boundaryX(i))
            if (d < bestDist) { bestDist = d; best = i }
        }
        if (best >= 0) {
            resizeIndex = best
            startX = mx
            var w0 = columnModel.get(best).width
            var w1 = best < columnModel.count - 2 ? columnModel.get(best + 1).width : 0
            startWidths = [w0, w1]
        }
    }

    // Drag the boundary: the neighbour column gives up the width (the last
    // column absorbs it implicitly), never shrinking below minColWidth.
    function applyResize(mx) {
        if (resizeIndex < 0) return
        var dx = mx - startX
        var w0 = startWidths[0]
        var newW = w0 + dx
        if (newW < minColWidth) { newW = minColWidth; dx = minColWidth - w0 }
        if (resizeIndex < columnModel.count - 2) {
            var w1 = startWidths[1]
            var newW1 = w1 - dx
            if (newW1 < minColWidth) { newW1 = minColWidth; dx = w1 - minColWidth; newW = w0 + dx }
            columnModel.setProperty(resizeIndex, "width", newW)
            columnModel.setProperty(resizeIndex + 1, "width", newW1)
        } else {
            if (newW > tableWidth - minColWidth) newW = tableWidth - minColWidth
            columnModel.setProperty(resizeIndex, "width", newW)
        }
    }

    Repeater {
        model: header.columnModel
        Rectangle {
            x: header.colX(index)
            width: header.colWidth(index)
            height: header.height
            color: "transparent"

            property bool isActiveSort: header.sortRole !== ""
                                        && model.role === header.sortRole

            Label {
                anchors.fill: parent
                text: model.title
                      + (parent.isActiveSort ? (header.sortAscending ? " ▲" : " ▼") : "")
                color: parent.isActiveSort ? "#ffffff" : "#cccccc"
                horizontalAlignment: model.hAlign
                verticalAlignment: Text.AlignVCenter
                font.bold: true
                leftPadding: 8
                rightPadding: 8
                elide: Text.ElideRight
                clip: true
            }
            Rectangle {
                visible: index < header.columnModel.count - 1
                anchors.right: parent.right
                anchors.top: parent.top
                anchors.bottom: parent.bottom
                width: 1
                color: "#000000"
            }
        }
    }

    MouseArea {
        anchors.fill: parent
        hoverEnabled: true
        cursorShape: header.resizeIndex >= 0 || header.nearBoundary(mouseX)
                     ? Qt.SplitHCursor : Qt.ArrowCursor

        // A press on a boundary starts a resize; a press elsewhere that is
        // released without dragging is a column click.
        property bool movedSincePress: false

        onPressed: function (mouse) {
            movedSincePress = false
            header.beginResize(mouse.x)
        }
        onPositionChanged: function (mouse) {
            movedSincePress = true
            if (header.resizeIndex >= 0)
                header.applyResize(mouse.x)
        }
        onReleased: function (mouse) {
            if (header.resizeIndex < 0 && !movedSincePress)
                header.columnClicked(header.columnAt(mouse.x))
            header.resizeIndex = -1
        }
    }
}
