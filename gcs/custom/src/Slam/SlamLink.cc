#include "SlamLink.h"

#include <QtCore/QJsonArray>
#include <QtCore/QJsonDocument>
#include <QtCore/QJsonObject>
#include <QtCore/QMutexLocker>
#include <QtCore/QSettings>
#include <QtCore/QtMath>

Q_LOGGING_CATEGORY(SlamLinkLog, "Peryton.SlamLink")

namespace {
constexpr const char *kSettingsGroup = "PerytonSlam";
constexpr int kReconnectMs = 2000;
constexpr int kStaleMs = 1500;   ///< no state for this long while connected -> mark pose/health stale
}

/*===========================================================================*/

SlamMapImageProvider::SlamMapImageProvider()
    : QQuickImageProvider(QQuickImageProvider::Image)
{
}

QImage SlamMapImageProvider::requestImage(const QString &id, QSize *size, const QSize &requestedSize)
{
    Q_UNUSED(id);
    Q_UNUSED(requestedSize);
    QMutexLocker lock(&_mutex);
    QImage img = _image.isNull() ? QImage(1, 1, QImage::Format_ARGB32) : _image;
    if (_image.isNull()) {
        img.fill(Qt::transparent);
    }
    if (size) {
        *size = img.size();
    }
    return img;
}

void SlamMapImageProvider::setImage(const QImage &image)
{
    QMutexLocker lock(&_mutex);
    _image = image;
}

/*===========================================================================*/

SlamLink::SlamLink(SlamMapImageProvider *imageProvider, QObject *parent)
    : QObject(parent)
    , _imageProvider(imageProvider)
{
    QSettings settings;
    settings.beginGroup(kSettingsGroup);
    _host = settings.value(QStringLiteral("host"), QStringLiteral("127.0.0.1")).toString();
    _port = settings.value(QStringLiteral("port"), 14600).toInt();
    _autoConnect = settings.value(QStringLiteral("autoConnect"), false).toBool();
    settings.endGroup();

    _statusText = tr("Not connected");

    (void) connect(&_socket, &QTcpSocket::connected, this, &SlamLink::_onConnected);
    (void) connect(&_socket, &QTcpSocket::disconnected, this, &SlamLink::_onDisconnected);
    (void) connect(&_socket, &QTcpSocket::readyRead, this, &SlamLink::_onReadyRead);
    (void) connect(&_socket, &QTcpSocket::errorOccurred, this, &SlamLink::_onError);

    _reconnectTimer.setInterval(kReconnectMs);
    (void) connect(&_reconnectTimer, &QTimer::timeout, this, &SlamLink::_onReconnectTimer);

    _staleTimer.setSingleShot(true);
    _staleTimer.setInterval(kStaleMs);
    (void) connect(&_staleTimer, &QTimer::timeout, this, &SlamLink::_onStaleTimer);

    if (_autoConnect) {
        QTimer::singleShot(0, this, &SlamLink::connectToDrone);
    }
}

SlamLink::~SlamLink()
{
    _reconnectTimer.stop();
    _socket.abort();
}

void SlamLink::setHost(const QString &host)
{
    const QString trimmed = host.trimmed();
    if (trimmed == _host) {
        return;
    }
    _host = trimmed;
    QSettings().setValue(QStringLiteral("%1/host").arg(kSettingsGroup), _host);
    emit hostChanged();
}

void SlamLink::setPort(int port)
{
    if (port == _port || port <= 0 || port > 65535) {
        return;
    }
    _port = port;
    QSettings().setValue(QStringLiteral("%1/port").arg(kSettingsGroup), _port);
    emit portChanged();
}

void SlamLink::setAutoConnect(bool autoConnect)
{
    if (autoConnect == _autoConnect) {
        return;
    }
    _autoConnect = autoConnect;
    QSettings().setValue(QStringLiteral("%1/autoConnect").arg(kSettingsGroup), _autoConnect);
    emit autoConnectChanged();
}

/*---------------------------------------------------------------------------*/
// Connection

void SlamLink::connectToDrone()
{
    _reconnectTimer.start();
    if (_socket.state() != QAbstractSocket::UnconnectedState) {
        _socket.abort();
    }
    _helloReceived = false;
    _rxBuffer.clear();
    _setStatus(tr("Connecting to %1:%2…").arg(_host).arg(_port));
    _socket.connectToHost(_host, static_cast<quint16>(_port));
}

void SlamLink::disconnectFromDrone()
{
    _reconnectTimer.stop();
    _socket.abort();
    _helloReceived = false;
    _resetVehicleState();
    _setStatus(tr("Not connected"));
}

void SlamLink::_onConnected()
{
    _socket.setSocketOption(QAbstractSocket::LowDelayOption, 1);
    _setStatus(tr("Connected, waiting for drone…"));
    _send(QJsonObject{{QStringLiteral("cmd"), QStringLiteral("hello")}});
}

void SlamLink::_onDisconnected()
{
    const bool wasConnected = _helloReceived;
    _helloReceived = false;
    _resetVehicleState();
    _setStatus(_reconnectTimer.isActive() ? tr("Link lost, retrying…") : tr("Not connected"));
    if (wasConnected) {
        _setLastMessage(tr("SLAM link to drone lost"), false);
    }
}

void SlamLink::_onError(QAbstractSocket::SocketError error)
{
    Q_UNUSED(error);
    qCDebug(SlamLinkLog) << "socket error" << _socket.errorString();
    if (!_helloReceived) {
        _setStatus(tr("Cannot reach %1:%2 (%3)").arg(_host).arg(_port).arg(_socket.errorString()));
    }
}

void SlamLink::_onReconnectTimer()
{
    if (_socket.state() == QAbstractSocket::UnconnectedState) {
        _socket.connectToHost(_host, static_cast<quint16>(_port));
    }
}

void SlamLink::_onStaleTimer()
{
    if (_hasPose || _healthState != 2) {
        _hasPose = false;
        _healthState = 2;
        _healthReason = tr("No data from drone");
        emit stateChanged();
    }
}

void SlamLink::_setStatus(const QString &text)
{
    _statusText = text;
    emit connectedChanged();
}

void SlamLink::_setLastMessage(const QString &text, bool ok)
{
    _lastMessage = text;
    _lastMessageOk = ok;
    emit lastMessageChanged();
}

void SlamLink::_resetVehicleState()
{
    _staleTimer.stop();
    _hasPose = false;
    _healthState = 2;
    _healthReason = tr("Not connected");
    _navMode = QStringLiteral("idle");
    _navMessage.clear();
    _hasTarget = false;
    emit stateChanged();
}

/*---------------------------------------------------------------------------*/
// Receive

void SlamLink::_onReadyRead()
{
    _rxBuffer += _socket.readAll();
    qsizetype nl;
    while ((nl = _rxBuffer.indexOf('\n')) >= 0) {
        const QByteArray line = _rxBuffer.left(nl);
        _rxBuffer.remove(0, nl + 1);
        if (!line.trimmed().isEmpty()) {
            handleLine(line);
        }
    }
    if (_rxBuffer.size() > kMaxRxBuffer) {
        qCWarning(SlamLinkLog) << "receive buffer overflow; dropping link";
        _rxBuffer.clear();
        _socket.abort();
    }
}

QVariantList SlamLink::_pointList(const QJsonArray &array)
{
    QVariantList out;
    out.reserve(array.size());
    for (const QJsonValue &v : array) {
        const QJsonArray p = v.toArray();
        if (p.size() >= 2) {
            out.append(QVariantMap{{QStringLiteral("x"), p.at(0).toDouble()}, {QStringLiteral("y"), p.at(1).toDouble()}});
        }
    }
    return out;
}

void SlamLink::handleLine(const QByteArray &line)
{
    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(line, &err);
    if (err.error != QJsonParseError::NoError || !doc.isObject()) {
        qCWarning(SlamLinkLog) << "bad message" << err.errorString();
        return;
    }
    const QJsonObject obj = doc.object();
    const QString type = obj.value(QStringLiteral("t")).toString();

    if (type == QStringLiteral("hello")) {
        _helloReceived = true;
        _setStatus(tr("Connected to %1").arg(_host));
    } else if (type == QStringLiteral("state")) {
        _handleState(obj);
    } else if (type == QStringLiteral("map")) {
        _handleMap(obj);
    } else if (type == QStringLiteral("trail")) {
        _trail = _pointList(obj.value(QStringLiteral("points")).toArray());
        emit trailChanged();
    } else if (type == QStringLiteral("path")) {
        _plannedPath = _pointList(obj.value(QStringLiteral("points")).toArray());
        emit plannedPathChanged();
    } else if (type == QStringLiteral("mission")) {
        _mission = obj.value(QStringLiteral("waypoints")).toArray().toVariantList();
        emit missionChanged();
    } else if (type == QStringLiteral("nogo")) {
        QVariantList zones;
        for (const QJsonValue &zv : obj.value(QStringLiteral("zones")).toArray()) {
            const QJsonObject z = zv.toObject();
            zones.append(QVariantMap{
                {QStringLiteral("name"), z.value(QStringLiteral("name")).toString()},
                {QStringLiteral("points"), _pointList(z.value(QStringLiteral("points")).toArray())},
                {QStringLiteral("zmin"), z.value(QStringLiteral("zmin")).toDouble(-1e5)},
                {QStringLiteral("zmax"), z.value(QStringLiteral("zmax")).toDouble(1e5)},
            });
        }
        _noGoZones = zones;
        emit noGoZonesChanged();
    } else if (type == QStringLiteral("maps")) {
        _savedMaps = obj.value(QStringLiteral("items")).toArray().toVariantList();
        _activeMap = obj.value(QStringLiteral("active")).toString();
        emit savedMapsChanged();
    } else if (type == QStringLiteral("ack")) {
        const QString cmd = obj.value(QStringLiteral("cmd")).toString();
        const bool ok = obj.value(QStringLiteral("ok")).toBool();
        const QString msg = obj.value(QStringLiteral("msg")).toString();
        _setLastMessage(msg, ok);
        emit ackReceived(cmd, ok, msg);
    }
}

void SlamLink::_handleState(const QJsonObject &obj)
{
    _staleTimer.start();

    const QJsonValue poseVal = obj.value(QStringLiteral("pose"));
    _hasPose = poseVal.isObject();
    if (_hasPose) {
        const QJsonObject p = poseVal.toObject();
        _poseX = p.value(QStringLiteral("x")).toDouble();
        _poseY = p.value(QStringLiteral("y")).toDouble();
        _poseZ = p.value(QStringLiteral("z")).toDouble();
        _poseYaw = p.value(QStringLiteral("yaw")).toDouble();
    }

    const QJsonObject h = obj.value(QStringLiteral("health")).toObject();
    _healthState = qBound(0, h.value(QStringLiteral("state")).toInt(2), 2);
    _healthReason = h.value(QStringLiteral("reason")).toString();
    const QJsonValue std = h.value(QStringLiteral("std"));
    _positionStd = std.isDouble() ? std.toDouble() : qQNaN();
    _trackedFeatures = h.value(QStringLiteral("features")).toInt(-1);
    _odomRate = h.value(QStringLiteral("rate")).toDouble();

    const QJsonObject n = obj.value(QStringLiteral("nav")).toObject();
    _navMode = n.value(QStringLiteral("mode")).toString(QStringLiteral("idle"));
    _navMessage = n.value(QStringLiteral("message")).toString();
    _waypointIndex = n.value(QStringLiteral("wp_index")).toInt(-1);
    const QJsonArray target = n.value(QStringLiteral("target")).toArray();
    _hasTarget = target.size() >= 2;
    if (_hasTarget) {
        _targetX = target.at(0).toDouble();
        _targetY = target.at(1).toDouble();
    }
    emit stateChanged();
}

QImage SlamLink::_colorizeMap(const QImage &grey)
{
    // Drone sends greyscale: 255 free, 128 unknown, 0 occupied. Recolour to match QGC's dark map look.
    const QColor freeColor(0xC9, 0xD1, 0xD9);
    const QColor unknownColor(0x3A, 0x41, 0x4A);
    const QColor occupiedColor(0x0B, 0x0E, 0x12);
    QImage indexed = grey.convertToFormat(QImage::Format_Grayscale8).convertToFormat(QImage::Format_Indexed8);
    QList<QRgb> table(256);
    for (int v = 0; v < 256; ++v) {
        QColor a, b;
        double t;
        if (v >= 128) {
            a = unknownColor; b = freeColor; t = (v - 128) / 127.0;
        } else {
            a = occupiedColor; b = unknownColor; t = v / 128.0;
        }
        table[v] = qRgb(qRound(a.red() + (b.red() - a.red()) * t),
                        qRound(a.green() + (b.green() - a.green()) * t),
                        qRound(a.blue() + (b.blue() - a.blue()) * t));
    }
    // Grayscale8 -> Indexed8 uses an identity grey table, so remapping the table recolours every pixel.
    indexed.setColorTable(table);
    return indexed.convertToFormat(QImage::Format_RGB32);
}

void SlamLink::_handleMap(const QJsonObject &obj)
{
    const QByteArray png = QByteArray::fromBase64(obj.value(QStringLiteral("png")).toString().toLatin1());
    QImage img;
    if (!img.loadFromData(png, "PNG")) {
        qCWarning(SlamLinkLog) << "could not decode map image";
        return;
    }
    _mapWidth = obj.value(QStringLiteral("w")).toInt(img.width());
    _mapHeight = obj.value(QStringLiteral("h")).toInt(img.height());
    _mapResolution = obj.value(QStringLiteral("res")).toDouble(0.05);
    _mapOriginX = obj.value(QStringLiteral("ox")).toDouble();
    _mapOriginY = obj.value(QStringLiteral("oy")).toDouble();
    if (_imageProvider) {
        _imageProvider->setImage(_colorizeMap(img));
    }
    _mapRevision++;
    emit mapChanged();
}

/*---------------------------------------------------------------------------*/
// Send

void SlamLink::_send(const QJsonObject &obj)
{
    if (_socket.state() != QAbstractSocket::ConnectedState) {
        _setLastMessage(tr("Not connected to the drone's SLAM link"), false);
        return;
    }
    QByteArray data = QJsonDocument(obj).toJson(QJsonDocument::Compact);
    data.append('\n');
    _socket.write(data);
}

void SlamLink::goTo(double x, double y, double z)
{
    _send(QJsonObject{{"cmd", "goto"}, {"x", x}, {"y", y}, {"z", z}});
}

void SlamLink::setMission(const QVariantList &waypoints)
{
    QJsonArray arr;
    int i = 1;
    for (const QVariant &v : waypoints) {
        const QVariantMap w = v.toMap();
        arr.append(QJsonObject{
            {"x", w.value("x").toDouble()}, {"y", w.value("y").toDouble()}, {"z", w.value("z").toDouble()},
            {"hold", w.value("hold", 0.0).toDouble()},
            {"name", w.value("name", QStringLiteral("WP%1").arg(i)).toString()},
        });
        i++;
    }
    _send(QJsonObject{{"cmd", "mission_set"}, {"waypoints", arr}});
}

void SlamLink::startMission() { _send(QJsonObject{{"cmd", "mission_start"}}); }
void SlamLink::pause() { _send(QJsonObject{{"cmd", "pause"}}); }
void SlamLink::resume() { _send(QJsonObject{{"cmd", "resume"}}); }
void SlamLink::cancel() { _send(QJsonObject{{"cmd", "cancel"}}); }
void SlamLink::returnViaExplored() { _send(QJsonObject{{"cmd", "return_explored"}}); }
void SlamLink::listMaps() { _send(QJsonObject{{"cmd", "map_list"}}); }
void SlamLink::saveMap(const QString &name) { _send(QJsonObject{{"cmd", "map_save"}, {"name", name}}); }
void SlamLink::loadMap(const QString &name) { _send(QJsonObject{{"cmd", "map_load"}, {"name", name}}); }

void SlamLink::setNoGoZones(const QVariantList &zones)
{
    QJsonArray arr;
    for (const QVariant &zv : zones) {
        const QVariantMap z = zv.toMap();
        QJsonArray pts;
        for (const QVariant &pv : z.value("points").toList()) {
            const QVariantMap p = pv.toMap();
            pts.append(QJsonArray{p.value("x").toDouble(), p.value("y").toDouble()});
        }
        arr.append(QJsonObject{{"name", z.value("name").toString()}, {"points", pts},
                               {"zmin", z.value("zmin", -1e5).toDouble()}, {"zmax", z.value("zmax", 1e5).toDouble()}});
    }
    _send(QJsonObject{{"cmd", "nogo_set"}, {"zones", arr}});
}

void SlamLink::relocalize(double x, double y, double yawDeg)
{
    _send(QJsonObject{{"cmd", "relocalize"}, {"x", x}, {"y", y}, {"yaw", yawDeg}});
}
