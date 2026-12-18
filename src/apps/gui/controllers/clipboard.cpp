#include "clipboard.h"

#include <QClipboard>
#include <QGuiApplication>

void Clipboard::copyText(const QString &text) const
{
    QClipboard *cb = QGuiApplication::clipboard();
    if (!cb)
        return;
    cb->setText(text, QClipboard::Clipboard);
    if (cb->supportsSelection())
        cb->setText(text, QClipboard::Selection);
}
