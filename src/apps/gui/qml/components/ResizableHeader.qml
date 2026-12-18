import QtQuick
import QtQuick.Controls

// Table header shared by the frame and device lists: one bold label per
// entry of `columnModel` (a ListModel with title, width, hAlign and optional
// role), drag-to-resize column boundaries (the boundaries right of a dragged
// one shift with it), and an optional sort indicator. The last column fills
// whatever is left of tableWidth; with `overflow` the table can be wider
// (contentWidth) and the caller scrolls it. A clean click (not
// on a boundary, no drag) emits columnClicked(index).
Rectangle {
    id: header

    property ListModel columnModel
    property real tableWidth: 0
    // Overflow: the table may be wider than tableWidth (the caller scrolls
    // it). The last column then keeps at least its own width and columns
    // can grow past the pane; without it everything fits in tableWidth.
    property bool overflow: false
    // Full table width: tableWidth, or more when overflowing.
    readonly property real contentWidth: {
        if (!columnModel || columnModel.count === 0) return tableWidth
        if (!overflow) return tableWidth
        var s = 0
        for (var k = 0; k < columnModel.count; k++)
            s += columnModel.get(k).width
        return Math.max(tableWidth, s)
    }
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
            return Math.max(minColWidth, contentWidth - s)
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
            startWidths = [columnModel.get(best).width]
        }
    }

    // Drag a boundary: only the column left of it changes width, and every
    // boundary to its right moves with it. The last column fills what is
    // left of tableWidth, so a column can grow until the last one is down
    // to minColWidth (when the table is already over-full it can still
    // shrink, just not grow). With overflow the table just gets wider.
    function applyResize(mx) {
        if (resizeIndex < 0) return
        var w0 = startWidths[0]
        var newW = Math.max(minColWidth, w0 + (mx - startX))
        var others = 0
        for (var k = 0; k < columnModel.count - 1; k++)
            if (k !== resizeIndex)
                others += columnModel.get(k).width
        if (!overflow) {
            var maxW = tableWidth - others - minColWidth
            newW = Math.min(newW, Math.max(maxW, w0))
        }
        columnModel.setProperty(resizeIndex, "width", newW)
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
