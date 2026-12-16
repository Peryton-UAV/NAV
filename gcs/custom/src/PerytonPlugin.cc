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
