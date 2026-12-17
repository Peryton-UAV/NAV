#pragma once

#include <QtQml/QQmlAbstractUrlInterceptor>

#include "QGCCorePlugin.h"

class QQmlApplicationEngine;
class SlamLink;
class SlamMapImageProvider;

Q_DECLARE_LOGGING_CATEGORY(PerytonLog)

/// Peryton GCS: stock QGroundControl plus a SLAM view (GPS-denied navigation) and a SLAM health
/// indicator in the toolbar. Everything else is unchanged QGC.
class PerytonPlugin : public QGCCorePlugin
{
    Q_OBJECT

public:
    explicit PerytonPlugin(QObject *parent = nullptr);

    static QGCCorePlugin *instance();

    QQmlApplicationEngine *createQmlApplicationEngine(QObject *parent) final;
    void destroyQmlApplicationEngine(QQmlApplicationEngine *qmlEngine) final;
    const QVariantList &toolBarIndicators() final;
    void paletteOverride(const QString &colorName, QGCPalette::PaletteColorInfo_t &colorInfo) final;

private:
    QQmlApplicationEngine *_qmlEngine = nullptr;
    class PerytonOverrideInterceptor *_urlInterceptor = nullptr;
    SlamLink *_slamLink = nullptr;
    QVariantList _toolBarIndicators;
};

/// Redirects qrc:/qml/... to qrc:/Custom/qml/... when an override exists (used to add SLAM to the view menu).
class PerytonOverrideInterceptor : public QQmlAbstractUrlInterceptor
{
public:
    QUrl intercept(const QUrl &url, QQmlAbstractUrlInterceptor::DataType type) final;
};
