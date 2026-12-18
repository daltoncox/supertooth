#pragma once

#include <QObject>
#include <QString>

#include <qqmlintegration.h>

/**
 * Minimal clipboard bridge for QML (plain Qt Quick has no clipboard API
 * outside TextEdit). Exposed as the `Clipboard` singleton.
 */
class Clipboard : public QObject
{
    Q_OBJECT
    QML_ELEMENT
    QML_SINGLETON

public:
    explicit Clipboard(QObject *parent = nullptr) : QObject(parent) {}

    /** Replace the system clipboard (and, on X11/Wayland, the primary selection). */
    Q_INVOKABLE void copyText(const QString &text) const;
};
