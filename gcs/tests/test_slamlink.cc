// Tests SlamLink against fixtures produced by the drone-side Python (peryton_nav.core.protocol).
#include "SlamLink.h"

#include <QtCore/QFile>
#include <QtCore/QJsonDocument>
#include <QtCore/QJsonObject>
#include <QtCore/QProcessEnvironment>
#include <QtNetwork/QTcpServer>
#include <QtNetwork/QTcpSocket>
#include <QtTest/QSignalSpy>
#include <QtTest/QTest>

class TestSlamLink : public QObject
{
    Q_OBJECT

private:
    QByteArray fixture(const char *name)
    {
        QFile f(QProcessEnvironment::systemEnvironment().value("FIXTURES") + "/" + name);
        if (!f.open(QIODevice::ReadOnly)) {
            qFatal("missing fixture %s", name);
        }
        return f.readAll().trimmed();
    }

private slots:
    void initTestCase() { QCoreApplication::setOrganizationName("PerytonTest"); }

    void parsesState()
    {
        SlamLink link(nullptr);
        QSignalSpy spy(&link, &SlamLink::stateChanged);
        link.handleLine(fixture("state.json"));
        QCOMPARE(spy.count(), 1);
        QVERIFY(link.hasPose());
        QCOMPARE(link.poseX(), 4.8);
        QCOMPARE(link.poseYaw(), 60.0);
        QCOMPARE(link.healthState(), 1);
        QCOMPARE(link.trackedFeatures(), 46);
        QCOMPARE(link.positionStd(), 0.31);
        QCOMPARE(link.navMode(), QString("mission"));
        QCOMPARE(link.waypointIndex(), 1);
        QVERIFY(link.hasTarget());
        QCOMPARE(link.targetY(), 7.6);
    }

    void nullStdIsNaN()
    {
        SlamLink link(nullptr);
        link.handleLine(R"({"t":"state","pose":null,"health":{"state":2,"reason":"x","std":null,"features":-1,"rate":0},"nav":{"mode":"idle","message":"","wp_index":-1,"target":null}})");
        QVERIFY(!link.hasPose());
        QVERIFY(qIsNaN(link.positionStd()));
        QVERIFY(!link.hasTarget());
    }

    void decodesAndColoursMap()
    {
        SlamMapImageProvider provider;
        SlamLink link(&provider);
        QSignalSpy spy(&link, &SlamLink::mapChanged);
        link.handleLine(fixture("map.json"));
        QCOMPARE(spy.count(), 1);
        QVERIFY(link.hasMap());
        QCOMPARE(link.mapWidth(), 3);
        QCOMPARE(link.mapHeight(), 2);
        QCOMPARE(link.mapResolution(), 0.5);
        QCOMPARE(link.mapOriginX(), -1.0);
        QSize size;
        const QImage img = provider.requestImage("1", &size, QSize());
        QCOMPARE(size, QSize(3, 2));
        // Grid rows (bottom first): [free, occupied, unknown], [unknown, unknown, free]; image row 0 = top
        QCOMPARE(img.pixelColor(2, 0), QColor(0xC9, 0xD1, 0xD9));   // top-right free
        QCOMPARE(img.pixelColor(0, 0), QColor(0x3A, 0x41, 0x4A));   // top-left unknown
        QCOMPARE(img.pixelColor(0, 1), QColor(0xC9, 0xD1, 0xD9));   // bottom-left free
        QCOMPARE(img.pixelColor(1, 1), QColor(0x0B, 0x0E, 0x12));   // bottom-middle occupied
    }

    void parsesListsAndAck()
    {
        SlamLink link(nullptr);
        link.handleLine(R"({"t":"trail","points":[[0,0],[1.5,2]]})");
        QCOMPARE(link.trail().size(), 2);
        QCOMPARE(link.trail().at(1).toMap().value("y").toDouble(), 2.0);
        link.handleLine(R"({"t":"nogo","zones":[{"name":"rack","points":[[0,0],[1,0],[1,1]],"zmin":0,"zmax":3}]})");
        QCOMPARE(link.noGoZones().size(), 1);
        QCOMPARE(link.noGoZones().at(0).toMap().value("points").toList().size(), 3);
        link.handleLine(R"({"t":"maps","items":[{"name":"Warehouse B","saved":"14 Dec 2026 10:00","size_kb":120}],"active":"Warehouse B"})");
        QCOMPARE(link.activeMap(), QString("Warehouse B"));
        QSignalSpy ack(&link, &SlamLink::ackReceived);
        link.handleLine(R"({"t":"ack","cmd":"goto","ok":false,"msg":"Goal is inside no-go zone 'rack'"})");
        QCOMPARE(ack.count(), 1);
        QVERIFY(!link.lastMessageOk());
        QVERIFY(link.lastMessage().contains("no-go"));
        link.handleLine("garbage{");   // must not crash
    }

    void sendsCommandsOverTcp()
    {
        QTcpServer server;
        QVERIFY(server.listen(QHostAddress::LocalHost, 0));
        SlamLink link(nullptr);
        link.setHost("127.0.0.1");
        link.setPort(server.serverPort());
        link.connectToDrone();
        QVERIFY(server.waitForNewConnection(3000));
        QTcpSocket *drone = server.nextPendingConnection();
        QTRY_VERIFY_WITH_TIMEOUT(drone->bytesAvailable() > 0, 3000);   // hello
        drone->write(R"({"t":"hello","protocol":1})" "\n");
        QTRY_VERIFY_WITH_TIMEOUT(link.connected(), 3000);

        link.goTo(1.5, -2.0, 1.8);
        link.setMission(QVariantList{QVariantMap{{"x", 1}, {"y", 2}, {"z", 2}, {"hold", 3}}, QVariantMap{{"x", 4}, {"y", 2}, {"z", 2.5}}});
        link.startMission();
        link.pause();
        link.resume();
        link.cancel();
        link.returnViaExplored();
        link.setNoGoZones(QVariantList{QVariantMap{{"name", "rack"}, {"points", QVariantList{QVariantMap{{"x", 0}, {"y", 0}}, QVariantMap{{"x", 1}, {"y", 0}}, QVariantMap{{"x", 1}, {"y", 1}}}}}});
        link.listMaps();
        link.saveMap("Warehouse B");
        link.loadMap("Warehouse B");
        link.relocalize(2.0, 3.0, 90.0);

        QByteArray all;
        QTRY_VERIFY_WITH_TIMEOUT((all += drone->readAll()).count('\n') >= 13, 3000);
        QFile out(QProcessEnvironment::systemEnvironment().value("CMD_OUT"));
        QVERIFY(out.open(QIODevice::WriteOnly));
        out.write(all);
    }

    void reportsLinkLoss()
    {
        QTcpServer server;
        QVERIFY(server.listen(QHostAddress::LocalHost, 0));
        SlamLink link(nullptr);
        link.setHost("127.0.0.1");
        link.setPort(server.serverPort());
        link.connectToDrone();
        QVERIFY(server.waitForNewConnection(3000));
        QTcpSocket *drone = server.nextPendingConnection();
        drone->write(R"({"t":"hello","protocol":1})" "\n");
        QTRY_VERIFY_WITH_TIMEOUT(link.connected(), 3000);
        drone->close();
        QTRY_VERIFY_WITH_TIMEOUT(!link.connected(), 3000);
        QVERIFY(!link.lastMessageOk());
        QVERIFY(link.statusText().contains("retrying"));
        link.disconnectFromDrone();
    }
};

QTEST_MAIN(TestSlamLink)
#include "test_slamlink.moc"
