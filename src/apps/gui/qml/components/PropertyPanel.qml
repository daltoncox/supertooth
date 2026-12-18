pragma ComponentBehavior: Bound

import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import Supertooth

// Key/value property pane shared by Device Info and Frame Info.
//
// Feed it with setItems(items, sameSubject). Each item is
//   { field, value, section?, kind?, sub?, list? }
// where kind is "text" (default), "chips" (list drawn as wrapping tags,
// after `sub` when set) or "afh" (value is a 79-char '#'/'.'/'?' channel
// map drawn as a grid). `value` is always the plain text used for copying.
//
// Rows are selected rather than text: click, Shift+click (range) and
// Ctrl+click (toggle); Ctrl+C copies the selection as aligned
// "Field: value" lines, Ctrl+A selects all, Esc clears, double-click copies
// one value. Right-click and the header's Copy menu also copy everything
// as plain text, Markdown or JSON.
Rectangle {
    id: panel

    property string title: ""
    property string emptyText: ""

    color: "#1e1e1e"

    // Selection is keyed by row key (section/field#occurrence), not index,
    // so in-place value refreshes keep it.
    property var selected: ({})
    property int selectedCount: 0
    property int anchorIndex: -1
    // Collapsed section names; kept across subjects on purpose.
    property var collapsed: ({})
    property real maxNameWidth: 80
    property bool hasSections: false

    readonly property int rowPad: 8
    readonly property real nameWidth: Math.max(60, Math.min(maxNameWidth + 12,
                                                            panel.width * 0.4))

    ListModel { id: rows }

    // Default control font, for measuring names and sizing chips.
    Label { id: fontProbe; visible: false }
    TextMetrics { id: nameMetrics; font: fontProbe.font }

    // ---- Data ------------------------------------------------------------

    function normalize(it) {
        var list = (it.list !== undefined && it.list !== null) ? it.list : []
        var chips = []
        for (var i = 0; i < list.length; i++)
            chips.push(String(list[i]))
        return {
            section: (it.section !== undefined && it.section !== null) ? String(it.section) : "",
            field: String(it.field),
            value: String(it.value),
            kind: it.kind ? String(it.kind) : "text",
            sub: it.sub ? String(it.sub) : "",
            chips: chips.join("\n")
        }
    }

    // sameSubject: the items describe the same device/frame as last time,
    // so keep the selection and scroll position.
    function setItems(items, sameSubject) {
        items = items || []
        var norm = []
        for (var i = 0; i < items.length; i++)
            norm.push(normalize(items[i]))

        if (!sameSubject) {
            selected = ({})
            selectedCount = 0
            anchorIndex = -1
        }

        var sameLayout = sameSubject && norm.length === rows.count
        for (var j = 0; sameLayout && j < norm.length; j++) {
            var cur = rows.get(j)
            sameLayout = cur.field === norm[j].field && cur.section === norm[j].section
                         && cur.kind === norm[j].kind
        }
        if (sameLayout) {
            for (var k = 0; k < norm.length; k++) {
                var r = rows.get(k)
                if (r.value !== norm[k].value) rows.setProperty(k, "value", norm[k].value)
                if (r.sub !== norm[k].sub) rows.setProperty(k, "sub", norm[k].sub)
                if (r.chips !== norm[k].chips) rows.setProperty(k, "chips", norm[k].chips)
            }
            return
        }

        var y = sameSubject ? view.contentY : 0
        var seen = {}
        var widest = 0
        var sections = false
        rows.clear()
        for (var m = 0; m < norm.length; m++) {
            var n = norm[m]
            var base = n.section + "/" + n.field
            seen[base] = (seen[base] || 0) + 1
            n.key = base + "#" + seen[base]
            if (n.section !== "") sections = true
            nameMetrics.text = n.field
            widest = Math.max(widest, nameMetrics.advanceWidth)
            rows.append(n)
        }
        hasSections = sections
        maxNameWidth = widest

        // Drop selected keys that no longer exist.
        var keep = {}, cnt = 0
        for (var q = 0; q < rows.count; q++) {
            var key = rows.get(q).key
            if (selected[key]) { keep[key] = true; cnt++ }
        }
        selected = keep
        selectedCount = cnt
        if (anchorIndex >= rows.count) anchorIndex = -1

        Qt.callLater(function () {
            view.contentY = Math.max(0, Math.min(y, view.contentHeight - view.height))
        })
    }

    function clear() { setItems([], false) }

    function rowAt(i) { return rows.get(i) }

    function isCollapsed(section) { return section !== "" && collapsed[section] === true }

    function toggleSection(section) {
        var c = Object.assign({}, collapsed)
        if (c[section]) delete c[section]
        else c[section] = true
        collapsed = c
    }

    // ---- Selection -------------------------------------------------------

    function selectOnly(i) {
        var s = {}
        s[rows.get(i).key] = true
        selected = s
        selectedCount = 1
        anchorIndex = i
    }

    function toggleRow(i) {
        var s = Object.assign({}, selected)
        var key = rows.get(i).key
        if (s[key]) { delete s[key]; selectedCount-- }
        else { s[key] = true; selectedCount++ }
        selected = s
        anchorIndex = i
    }

    function selectRange(i) {
        if (anchorIndex < 0 || anchorIndex >= rows.count) { selectOnly(i); return }
        var s = {}, cnt = 0
        var lo = Math.min(anchorIndex, i), hi = Math.max(anchorIndex, i)
        for (var k = lo; k <= hi; k++) {
            var r = rows.get(k)
            if (isCollapsed(r.section)) continue
            s[r.key] = true
            cnt++
        }
        selected = s
        selectedCount = cnt
    }

    function selectAll() {
        var s = {}
        for (var k = 0; k < rows.count; k++) s[rows.get(k).key] = true
        selected = s
        selectedCount = rows.count
    }

    function clearSelection() {
        selected = ({})
        selectedCount = 0
        anchorIndex = -1
    }

    function rowsWhere(pred) {
        var out = []
        for (var k = 0; k < rows.count; k++) {
            var r = rows.get(k)
            if (pred(r)) out.push({ section: r.section, field: r.field, value: r.value,
                                    kind: r.kind, sub: r.sub, chips: r.chips })
        }
        return out
    }
    function allRows() { return rowsWhere(function () { return true }) }
    function selectedRows() { return rowsWhere(function (r) { return panel.selected[r.key] === true }) }

    // ---- Formatting ------------------------------------------------------

    function padRight(s, w) {
        while (s.length < w) s += " "
        return s
    }

    function spansSections(list) {
        for (var i = 1; i < list.length; i++)
            if (list[i].section !== list[0].section) return true
        return false
    }

    // "Field:  value" lines, names padded to the widest; "[Section]" lines
    // only when the rows come from more than one section (or withHeaders).
    function formatText(list, withHeaders) {
        var w = 0
        for (var i = 0; i < list.length; i++) w = Math.max(w, list[i].field.length + 1)
        var multi = withHeaders || spansSections(list)
        var out = [], last = null
        for (var j = 0; j < list.length; j++) {
            var r = list[j]
            if (multi && r.section !== "" && r.section !== last) {
                if (out.length) out.push("")
                out.push("[" + r.section + "]")
            }
            last = r.section
            out.push(padRight(r.field + ":", w) + " " + r.value)
        }
        return out.join("\n")
    }

    function mdEscape(s) { return s.replace(/\\/g, "\\\\").replace(/\|/g, "\\|") }

    function formatMarkdown(list) {
        var out = [], last = null
        for (var i = 0; i < list.length; i++) {
            var r = list[i]
            if (i === 0 || r.section !== last) {
                if (out.length) out.push("")
                if (r.section !== "") out.push("### " + r.section, "")
                out.push("| Field | Value |", "| --- | --- |")
            }
            last = r.section
            var v = r.kind === "afh" ? "`" + r.value + "`" : mdEscape(r.value)
            out.push("| " + mdEscape(r.field) + " | " + v + " |")
        }
        return out.join("\n")
    }

    function jsonValue(r) {
        if (r.kind === "chips") {
            var items = r.chips === "" ? [] : r.chips.split("\n")
            return r.sub !== "" ? { value: r.sub, items: items } : items
        }
        return r.value
    }

    // {section: {field: value}} (flat when there are no sections); a
    // repeated field (e.g. several "Service" rows) becomes an array.
    function formatJson(list) {
        var root = {}
        var multi = {}  // "section/field" -> already collected into an array
        for (var i = 0; i < list.length; i++) {
            var r = list[i]
            var obj = root
            if (r.section !== "") {
                if (!root[r.section]) root[r.section] = {}
                obj = root[r.section]
            }
            var v = jsonValue(r)
            var mk = r.section + "/" + r.field
            if (!Object.prototype.hasOwnProperty.call(obj, r.field)) {
                obj[r.field] = v
            } else {
                if (!multi[mk]) {
                    obj[r.field] = [obj[r.field]]
                    multi[mk] = true
                }
                obj[r.field].push(v)
            }
        }
        return JSON.stringify(root, null, 2)
    }

    function copy(text, what) {
        if (text === "") return
        Clipboard.copyText(text)
        copiedLabel.text = "Copied " + what
        copiedLabel.opacity = 1
        copiedTimer.restart()
    }

    function copySelected() {
        var list = selectedRows()
        if (list.length === 1) copy(formatText(list, false), "1 row")
        else if (list.length > 1) copy(formatText(list, false), list.length + " rows")
    }

    function copyAll(format) {
        var list = allRows()
        if (list.length === 0) return
        if (format === "markdown") copy(formatMarkdown(list), "as Markdown")
        else if (format === "json") copy(formatJson(list), "as JSON")
        else copy(formatText(list, hasSections), "all")
    }

    // ---- UI ----------------------------------------------------------------

    ColumnLayout {
        anchors.fill: parent
        spacing: 0

        Rectangle {
            id: header
            Layout.fillWidth: true
            Layout.preferredHeight: 24
            color: "#2d2d2d"

            Label {
                anchors.left: parent.left
                anchors.verticalCenter: parent.verticalCenter
                leftPadding: 8
                text: panel.title
                color: "#cccccc"
                font.bold: true
            }

            Label {
                id: copiedLabel
                anchors.right: copyButton.left
                anchors.rightMargin: 10
                anchors.verticalCenter: parent.verticalCenter
                color: "#4EC9B0"
                opacity: 0
                Behavior on opacity { NumberAnimation { duration: 250 } }
            }
            Timer {
                id: copiedTimer
                interval: 1500
                onTriggered: copiedLabel.opacity = 0
            }

            Label {
                id: copyButton
                anchors.right: parent.right
                anchors.verticalCenter: parent.verticalCenter
                rightPadding: 10
                leftPadding: 10
                text: "Copy ▾"
                enabled: rows.count > 0
                color: !enabled ? "#666666" : (copyMA.containsMouse ? "#ffffff" : "#cccccc")
                font.bold: true

                MouseArea {
                    id: copyMA
                    anchors.fill: parent
                    hoverEnabled: true
                    cursorShape: Qt.PointingHandCursor
                    enabled: parent.enabled
                    onClicked: copyAllMenu.popup(copyButton, 0, copyButton.height)
                }
            }

            CompactMenu {
                id: copyAllMenu
                Action {
                    text: panel.selectedCount > 0
                          ? "Copy selected rows (" + panel.selectedCount + ")"
                          : "Copy selected rows (click or Shift/Ctrl+click rows first)"
                    enabled: panel.selectedCount > 0
                    onTriggered: panel.copySelected()
                }
                CompactMenu.Separator { }
                Action { text: "Copy all as text";     onTriggered: panel.copyAll("text") }
                Action { text: "Copy all as Markdown"; onTriggered: panel.copyAll("markdown") }
                Action { text: "Copy all as JSON";     onTriggered: panel.copyAll("json") }
            }
        }

        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 1
            color: "#000000"
        }

        ListView {
            id: view
            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true
            model: rows
            keyNavigationEnabled: false
            boundsBehavior: Flickable.StopAtBounds
            ScrollBar.vertical: ScrollBar { id: vbar }

            Label {
                anchors.centerIn: parent
                visible: rows.count === 0 && panel.emptyText !== ""
                text: panel.emptyText
                color: "#858585"
            }

            Keys.onPressed: function (event) {
                if (event.matches(StandardKey.Copy)) {
                    panel.copySelected()
                    event.accepted = true
                } else if (event.matches(StandardKey.SelectAll)) {
                    panel.selectAll()
                    event.accepted = true
                } else if (event.key === Qt.Key_Escape) {
                    panel.clearSelection()
                    event.accepted = true
                }
            }

            section.property: "section"
            section.criteria: ViewSection.FullString
            section.delegate: Rectangle {
                id: sectionItem
                required property string section
                width: view.width
                height: section === "" ? 0 : 22
                visible: section !== ""
                color: sectionHover.hovered ? "#2f2f30" : "#252526"

                Label {
                    anchors.left: parent.left
                    anchors.verticalCenter: parent.verticalCenter
                    leftPadding: 6
                    text: (panel.isCollapsed(sectionItem.section) ? "▸  " : "▾  ")
                          + sectionItem.section
                    color: "#d7ba7d"
                    font.bold: true
                }
                HoverHandler { id: sectionHover }
                TapHandler { onTapped: panel.toggleSection(sectionItem.section) }
            }

            delegate: Rectangle {
                id: rowItem
                required property int index
                required property string section
                required property string field
                required property string value
                required property string kind
                required property string sub
                required property string chips
                required property string key

                readonly property bool hidden: panel.isCollapsed(section)
                readonly property bool isSelected: panel.selected[key] === true
                readonly property real valueX: panel.rowPad + (panel.hasSections ? 10 : 0)
                                               + panel.nameWidth + 8
                readonly property real valueWidth: Math.max(40, width - valueX
                                                    - (vbar.visible ? vbar.width : 0) - 4)

                width: view.width
                visible: !hidden
                height: hidden ? 0 : Math.max(22, valueLoader.height + 6)
                color: isSelected ? "#264f78" : (rowHover.hovered ? "#2a2d2e" : "transparent")

                HoverHandler { id: rowHover }

                MouseArea {
                    anchors.fill: parent
                    acceptedButtons: Qt.LeftButton | Qt.RightButton
                    onPressed: function (mouse) {
                        view.forceActiveFocus()
                        if (mouse.button === Qt.RightButton) {
                            if (!rowItem.isSelected) panel.selectOnly(rowItem.index)
                            rowMenu.rowIndex = rowItem.index
                            rowMenu.popup(rowItem, mouse.x, mouse.y)
                            return
                        }
                        if (mouse.modifiers & Qt.ShiftModifier)
                            panel.selectRange(rowItem.index)
                        else if (mouse.modifiers & Qt.ControlModifier)
                            panel.toggleRow(rowItem.index)
                        else
                            panel.selectOnly(rowItem.index)
                    }
                    onDoubleClicked: function (mouse) {
                        if (mouse.button === Qt.LeftButton)
                            panel.copy(rowItem.value, rowItem.field)
                    }
                }

                Label {
                    id: nameLabel
                    x: panel.rowPad + (panel.hasSections ? 10 : 0)
                    y: 4
                    width: panel.nameWidth
                    text: rowItem.field
                    color: "#9cdcfe"
                    elide: Text.ElideRight
                    HoverHandler { id: nameHover }
                    ToolTip.visible: nameHover.hovered && nameLabel.truncated
                    ToolTip.text: rowItem.field
                    ToolTip.delay: 400
                }

                Loader {
                    id: valueLoader
                    x: rowItem.valueX
                    y: 4
                    width: rowItem.valueWidth
                    sourceComponent: rowItem.kind === "chips" ? chipsComp
                                   : rowItem.kind === "afh" ? afhComp : textComp
                }

                Component {
                    id: textComp
                    Label {
                        width: rowItem.valueWidth
                        text: rowItem.value
                        color: "#cccccc"
                        wrapMode: Text.Wrap
                    }
                }

                Component {
                    id: chipsComp
                    Column {
                        width: rowItem.valueWidth
                        spacing: 3
                        Label {
                            visible: rowItem.sub !== ""
                            width: parent.width
                            text: rowItem.sub
                            color: "#cccccc"
                            wrapMode: Text.Wrap
                        }
                        Flow {
                            width: parent.width
                            spacing: 4
                            Repeater {
                                model: rowItem.chips === "" ? [] : rowItem.chips.split("\n")
                                delegate: Rectangle {
                                    id: chip
                                    required property string modelData
                                    width: Math.min(chipText.implicitWidth + 12, rowItem.valueWidth)
                                    height: chipText.implicitHeight + 4
                                    radius: 3
                                    color: "#2d2d30"
                                    border.color: "#3f3f46"
                                    Label {
                                        id: chipText
                                        anchors.centerIn: parent
                                        width: Math.min(implicitWidth, parent.width - 12)
                                        text: chip.modelData
                                        color: "#cccccc"
                                        elide: Text.ElideRight
                                        font.pointSize: Math.max(7, fontProbe.font.pointSize - 1)
                                    }
                                }
                            }
                        }
                    }
                }

                Component {
                    id: afhComp
                    Flow {
                        width: rowItem.valueWidth
                        spacing: 2
                        Repeater {
                            model: rowItem.value.length
                            delegate: Rectangle {
                                required property int index
                                readonly property string st: rowItem.value.charAt(index)
                                width: 9
                                height: 14
                                radius: 1
                                color: st === "#" ? "#4EC9B0" : st === "." ? "#3c3c3c" : "transparent"
                                border.color: st === "?" ? "#6a6a6a" : "transparent"
                                border.width: 1
                                // Mark every 10th channel so positions are easy to read.
                                Rectangle {
                                    visible: index % 10 === 0
                                    anchors.bottom: parent.bottom
                                    anchors.horizontalCenter: parent.horizontalCenter
                                    width: 3; height: 2
                                    color: "#d7ba7d"
                                }
                                HoverHandler { id: cellHover }
                                ToolTip.visible: cellHover.hovered
                                ToolTip.delay: 150
                                ToolTip.text: "ch " + index + " (" + (2402 + index) + " MHz): "
                                              + (st === "#" ? "used" : st === "." ? "unused" : "unknown")
                            }
                        }
                    }
                }
            }
        }
    }

    CompactMenu {
        id: rowMenu
        property int rowIndex: -1
        readonly property bool valid: rowIndex >= 0 && rowIndex < rows.count
        Action {
            text: "Copy value"
            enabled: rowMenu.valid
            onTriggered: {
                var r = panel.rowAt(rowMenu.rowIndex)
                panel.copy(r.value, r.field)
            }
        }
        Action {
            text: "Copy row (name: value)"
            enabled: rowMenu.valid
            onTriggered: {
                var r = panel.rowAt(rowMenu.rowIndex)
                panel.copy(r.field + ": " + r.value, "1 row")
            }
        }
        Action {
            text: "Copy selected rows (" + panel.selectedCount + ")"
            enabled: panel.selectedCount > 0
            onTriggered: panel.copySelected()
        }
        CompactMenu.Separator { }
        Action { text: "Copy all as text";     onTriggered: panel.copyAll("text") }
        Action { text: "Copy all as Markdown"; onTriggered: panel.copyAll("markdown") }
        Action { text: "Copy all as JSON";     onTriggered: panel.copyAll("json") }
        CompactMenu.Separator { }
        Action { text: "Select all"; onTriggered: panel.selectAll() }
    }
}
