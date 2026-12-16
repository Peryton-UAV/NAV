#pragma once

#include <QtCore/QLoggingCategory>
#include <QtCore/QMutex>
#include <QtCore/QObject>
#include <QtCore/QTimer>
#include <QtCore/QVariantList>
#include <QtGui/QImage>
#include <QtNetwork/QTcpSocket>
#include <QtQuick/QQuickImageProvider>

Q_DECLARE_LOGGING_CATEGORY(SlamLinkLog)

/// Serves the latest SLAM occupancy map to QML as image://slammap/<revision>
class SlamMapImageProvider : public QQuickImageProvider
{
public:
    static constexpr const char *ProviderId = "slammap";

    SlamMapImageProvider();
    QImage requestImage(const QString &id, QSize *size, const QSize &requestedSize) final;
    void setImage(const QImage &image);

private:
    QMutex _mutex;
    QImage _image;
};

/// TCP link to the drone's peryton_nav gcs_bridge (newline-delimited JSON, see docs/protocol.md).
/// All coordinates are in the SLAM map frame: metres, x east / y north / z up, yaw in degrees (ENU).
class SlamLink : public QObject
{
    Q_OBJECT

    Q_PROPERTY(bool         connected       READ connected       NOTIFY connectedChanged)
    Q_PROPERTY(QString      statusText      READ statusText      NOTIFY connectedChanged)
    Q_PROPERTY(QString      host            READ host            WRITE setHost        NOTIFY hostChanged)
    Q_PROPERTY(int          port            READ port            WRITE setPort        NOTIFY portChanged)
    Q_PROPERTY(bool         autoConnect     READ autoConnect     WRITE setAutoConnect NOTIFY autoConnectChanged)

    Q_PROPERTY(bool         hasPose         READ hasPose         NOTIFY stateChanged)
    Q_PROPERTY(double       poseX           READ poseX           NOTIFY stateChanged)
    Q_PROPERTY(double       poseY           READ poseY           NOTIFY stateChanged)
    Q_PROPERTY(double       poseZ           READ poseZ           NOTIFY stateChanged)
    Q_PROPERTY(double       poseYaw         READ poseYaw         NOTIFY stateChanged)
    Q_PROPERTY(int          healthState     READ healthState     NOTIFY stateChanged)   ///< 0 GOOD, 1 DEGRADED, 2 LOST
    Q_PROPERTY(QString      healthReason    READ healthReason    NOTIFY stateChanged)
    Q_PROPERTY(double       positionStd     READ positionStd     NOTIFY stateChanged)   ///< NaN if unknown
    Q_PROPERTY(int          trackedFeatures READ trackedFeatures NOTIFY stateChanged)   ///< -1 if unknown
    Q_PROPERTY(double       odomRate        READ odomRate        NOTIFY stateChanged)
    Q_PROPERTY(QString      navMode         READ navMode         NOTIFY stateChanged)   ///< idle goto mission return paused
    Q_PROPERTY(QString      navMessage      READ navMessage      NOTIFY stateChanged)
    Q_PROPERTY(int          waypointIndex   READ waypointIndex   NOTIFY stateChanged)
    Q_PROPERTY(bool         hasTarget       READ hasTarget       NOTIFY stateChanged)
    Q_PROPERTY(double       targetX         READ targetX         NOTIFY stateChanged)
    Q_PROPERTY(double       targetY         READ targetY         NOTIFY stateChanged)

    Q_PROPERTY(QVariantList trail           READ trail           NOTIFY trailChanged)        ///< [{x,y}]
    Q_PROPERTY(QVariantList plannedPath     READ plannedPath     NOTIFY plannedPathChanged)  ///< [{x,y}]
    Q_PROPERTY(QVariantList mission         READ mission         NOTIFY missionChanged)      ///< [{x,y,z,hold,name}]
    Q_PROPERTY(QVariantList noGoZones       READ noGoZones       NOTIFY noGoZonesChanged)    ///< [{name,points:[{x,y}],zmin,zmax}]
    Q_PROPERTY(QVariantList savedMaps       READ savedMaps       NOTIFY savedMapsChanged)    ///< [{name,saved,size_kb}]
    Q_PROPERTY(QString      activeMap       READ activeMap       NOTIFY savedMapsChanged)

    Q_PROPERTY(bool         hasMap          READ hasMap          NOTIFY mapChanged)
    Q_PROPERTY(int          mapRevision     READ mapRevision     NOTIFY mapChanged)
    Q_PROPERTY(int          mapWidth        READ mapWidth        NOTIFY mapChanged)   ///< cells
    Q_PROPERTY(int          mapHeight       READ mapHeight       NOTIFY mapChanged)
    Q_PROPERTY(double       mapResolution   READ mapResolution   NOTIFY mapChanged)   ///< m per cell
    Q_PROPERTY(double       mapOriginX      READ mapOriginX      NOTIFY mapChanged)   ///< map-frame x of the bottom-left corner
    Q_PROPERTY(double       mapOriginY      READ mapOriginY      NOTIFY mapChanged)

    Q_PROPERTY(QString      lastMessage     READ lastMessage     NOTIFY lastMessageChanged)
    Q_PROPERTY(bool         lastMessageOk   READ lastMessageOk   NOTIFY lastMessageChanged)

public:
    explicit SlamLink(SlamMapImageProvider *imageProvider, QObject *parent = nullptr);
    ~SlamLink() override;

    Q_INVOKABLE void connectToDrone();
    Q_INVOKABLE void disconnectFromDrone();

    Q_INVOKABLE void goTo(double x, double y, double z);
    Q_INVOKABLE void setMission(const QVariantList &waypoints);
    Q_INVOKABLE void startMission();
    Q_INVOKABLE void pause();
    Q_INVOKABLE void resume();
    Q_INVOKABLE void cancel();
    Q_INVOKABLE void returnViaExplored();
    Q_INVOKABLE void setNoGoZones(const QVariantList &zones);
    Q_INVOKABLE void listMaps();
    Q_INVOKABLE void saveMap(const QString &name);
    Q_INVOKABLE void loadMap(const QString &name);
    Q_INVOKABLE void relocalize(double x, double y, double yawDeg);

    bool connected() const { return _socket.state() == QAbstractSocket::ConnectedState && _helloReceived; }
    QString statusText() const { return _statusText; }
    QString host() const { return _host; }
    int port() const { return _port; }
    bool autoConnect() const { return _autoConnect; }
    void setHost(const QString &host);
    void setPort(int port);
    void setAutoConnect(bool autoConnect);

    bool hasPose() const { return _hasPose; }
    double poseX() const { return _poseX; }
    double poseY() const { return _poseY; }
    double poseZ() const { return _poseZ; }
    double poseYaw() const { return _poseYaw; }
    int healthState() const { return _healthState; }
    QString healthReason() const { return _healthReason; }
    double positionStd() const { return _positionStd; }
    int trackedFeatures() const { return _trackedFeatures; }
    double odomRate() const { return _odomRate; }
    QString navMode() const { return _navMode; }
    QString navMessage() const { return _navMessage; }
    int waypointIndex() const { return _waypointIndex; }
    bool hasTarget() const { return _hasTarget; }
    double targetX() const { return _targetX; }
    double targetY() const { return _targetY; }

    QVariantList trail() const { return _trail; }
    QVariantList plannedPath() const { return _plannedPath; }
    QVariantList mission() const { return _mission; }
    QVariantList noGoZones() const { return _noGoZones; }
    QVariantList savedMaps() const { return _savedMaps; }
    QString activeMap() const { return _activeMap; }

    bool hasMap() const { return _mapRevision > 0; }
    int mapRevision() const { return _mapRevision; }
    int mapWidth() const { return _mapWidth; }
    int mapHeight() const { return _mapHeight; }
    double mapResolution() const { return _mapResolution; }
    double mapOriginX() const { return _mapOriginX; }
    double mapOriginY() const { return _mapOriginY; }

    QString lastMessage() const { return _lastMessage; }
    bool lastMessageOk() const { return _lastMessageOk; }

    /// Exposed for unit tests: process one received JSON line.
    void handleLine(const QByteArray &line);

signals:
    void connectedChanged();
    void hostChanged();
    void portChanged();
    void autoConnectChanged();
    void stateChanged();
    void trailChanged();
    void plannedPathChanged();
    void missionChanged();
    void noGoZonesChanged();
    void savedMapsChanged();
    void mapChanged();
    void lastMessageChanged();
    void ackReceived(const QString &cmd, bool ok, const QString &message);

private slots:
    void _onConnected();
    void _onDisconnected();
    void _onReadyRead();
    void _onError(QAbstractSocket::SocketError error);
    void _onReconnectTimer();
    void _onStaleTimer();

private:
    void _send(const QJsonObject &obj);
    void _setStatus(const QString &text);
    void _setLastMessage(const QString &text, bool ok);
    void _handleState(const QJsonObject &obj);
    void _handleMap(const QJsonObject &obj);
    void _resetVehicleState();
    static QVariantList _pointList(const QJsonArray &array);
    static QImage _colorizeMap(const QImage &grey);

    SlamMapImageProvider *_imageProvider = nullptr;
    QTcpSocket _socket;
    QByteArray _rxBuffer;
    QTimer _reconnectTimer;
    QTimer _staleTimer;
    bool _helloReceived = false;
    QString _statusText;

    QString _host;
    int _port = 14600;
    bool _autoConnect = false;

    bool _hasPose = false;
    double _poseX = 0, _poseY = 0, _poseZ = 0, _poseYaw = 0;
    int _healthState = 2;
    QString _healthReason;
    double _positionStd = qQNaN();
    int _trackedFeatures = -1;
    double _odomRate = 0;
    QString _navMode = QStringLiteral("idle");
    QString _navMessage;
    int _waypointIndex = -1;
    bool _hasTarget = false;
    double _targetX = 0, _targetY = 0;

    QVariantList _trail;
    QVariantList _plannedPath;
    QVariantList _mission;
    QVariantList _noGoZones;
    QVariantList _savedMaps;
    QString _activeMap;

    int _mapRevision = 0;
    int _mapWidth = 0, _mapHeight = 0;
    double _mapResolution = 0.05, _mapOriginX = 0, _mapOriginY = 0;

    QString _lastMessage;
    bool _lastMessageOk = true;

    static constexpr int kMaxRxBuffer = 32 * 1024 * 1024;
};
