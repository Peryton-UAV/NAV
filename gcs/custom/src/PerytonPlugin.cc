#include "PerytonPlugin.h"
#include "SlamLink.h"

#include <QtCore/QApplicationStatic>
#include <QtCore/QFile>
#include <QtQml/QQmlApplicationEngine>
#include <QtQml/qqml.h>

Q_LOGGING_CATEGORY(PerytonLog, "Peryton.Plugin")

Q_APPLICATION_STATIC(PerytonPlugin, _perytonPluginInstance);

PerytonPlugin::PerytonPlugin(QObject *parent)
    : QGCCorePlugin(parent)
{
}

QGCCorePlugin *PerytonPlugin::instance()
{
    return _perytonPluginInstance();
}

QQmlApplicationEngine *PerytonPlugin::createQmlApplicationEngine(QObject *parent)
{
    _qmlEngine = QGCCorePlugin::createQmlApplicationEngine(parent);

    _urlInterceptor = new PerytonOverrideInterceptor();
    _qmlEngine->addUrlInterceptor(_urlInterceptor);

    // The engine takes ownership of the image provider.
    auto *mapProvider = new SlamMapImageProvider();
    _qmlEngine->addImageProvider(QLatin1String(SlamMapImageProvider::ProviderId), mapProvider);

    _slamLink = new SlamLink(mapProvider, this);
    qmlRegisterSingletonInstance("Peryton.Slam", 1, 0, "SlamLink", _slamLink);

    return _qmlEngine;
}

void PerytonPlugin::destroyQmlApplicationEngine(QQmlApplicationEngine *qmlEngine)
{
    if (qmlEngine && (qmlEngine == _qmlEngine)) {
        qmlEngine->removeUrlInterceptor(_urlInterceptor);
        delete _urlInterceptor;
        _urlInterceptor = nullptr;
        _qmlEngine = nullptr;
    }
    QGCCorePlugin::destroyQmlApplicationEngine(qmlEngine);
}

const QVariantList &PerytonPlugin::toolBarIndicators()
{
    if (_toolBarIndicators.isEmpty()) {
        _toolBarIndicators = QGCCorePlugin::toolBarIndicators();
        _toolBarIndicators.append(QVariant::fromValue(QUrl::fromUserInput(QStringLiteral("qrc:/qml/Peryton/Slam/SlamToolbarIndicator.qml"))));
    }
    return _toolBarIndicators;
}

void PerytonPlugin::paletteOverride(const QString &colorName, QGCPalette::PaletteColorInfo_t &colorInfo)
{
    // Peryton is black and white: replace QGC's purple branding with near-black and a neutral accent.
    auto setAll = [&colorInfo](const QColor &light, const QColor &dark) {
        colorInfo[QGCPalette::Light][QGCPalette::ColorGroupEnabled]  = light;
        colorInfo[QGCPalette::Light][QGCPalette::ColorGroupDisabled] = light;
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupEnabled]   = dark;
        colorInfo[QGCPalette::Dark][QGCPalette::ColorGroupDisabled]  = dark;
    };
    if (colorName == QStringLiteral("brandingPurple")) {
        setAll(QColor(0x0B, 0x0C, 0x0E), QColor(0x0B, 0x0C, 0x0E));   // toolbar status background
    } else if (colorName == QStringLiteral("brandingBlue")) {
        setAll(QColor(0x2B, 0x2F, 0x36), QColor(0xC9, 0xD1, 0xD9));   // accents (sliders etc.)
    }
}

QUrl PerytonOverrideInterceptor::intercept(const QUrl &url, QQmlAbstractUrlInterceptor::DataType type)
{
    if ((type == QQmlAbstractUrlInterceptor::QmlFile || type == QQmlAbstractUrlInterceptor::UrlString)
            && url.scheme() == QStringLiteral("qrc")) {
        const QString overrideRes = QStringLiteral(":/Custom%1").arg(url.path());
        if (QFile::exists(overrideRes)) {
            QUrl result;
            result.setScheme(QStringLiteral("qrc"));
            result.setPath(overrideRes.mid(1));
            return result;
        }
    }
    return url;
}
