import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

import Peryton.Slam

// SLAM view: GPS-denied navigation on the drone's SLAM map.
// Opened from QGC's view menu (Q button > SLAM), next to Fly / Plan / Analyze.
Item {
    id: root

    property var  _activeVehicle:   QGroundControl.multiVehicleManager.activeVehicle
    property real _margin:          ScreenTools.defaultFontPixelWidth
    property real _panelWidth:      ScreenTools.defaultFontPixelWidth * 40

    // Drafts: edited here, sent to the drone explicitly
    property var  draftMission:     []
    property var  draftZones:       []
    property var  draftZonePoints:  []
    property bool missionDirty:     false
    property bool zonesDirty:       false
    property real defaultAltitude:  1.5

    QGCPalette { id: qgcPal; colorGroupEnabled: enabled }

    function _copy(list) { return JSON.parse(JSON.stringify(list)) }

    Component.onCompleted: {
        draftMission = _copy(SlamLink.mission)
        draftZones = _copy(SlamLink.noGoZones)
    }

    Connections {
        target: SlamLink
        function onMissionChanged()   { if (!root.missionDirty) root.draftMission = root._copy(SlamLink.mission) }
        function onNoGoZonesChanged() { if (!root.zonesDirty) root.draftZones = root._copy(SlamLink.noGoZones) }
        function onAckReceived(cmd, ok, message) {
            if (ok && cmd === "mission_set") root.missionDirty = false
            if (ok && cmd === "nogo_set")    root.zonesDirty = false
        }
    }

    function setTool(mode) {
        mapView.toolMode = (mapView.toolMode === mode) ? "" : mode
        if (mapView.toolMode !== "goto") mapView.pendingGoal = null
        if (mapView.toolMode !== "relocalize") mapView.relocalizePoint = null
        if (mapView.toolMode !== "nogo") draftZonePoints = []
        if (mode === "waypoint") sidePanel.currentTab = 1
        if (mode === "nogo") sidePanel.currentTab = 2
        if (mode === "relocalize") sidePanel.currentTab = 3
    }

    function finishZone() {
        if (draftZonePoints.length >= 3) {
            var z = draftZones.slice()
            z.push({ name: qsTr("Zone %1").arg(z.length + 1), points: draftZonePoints, zmin: -100000, zmax: 100000 })
            draftZones = z
            zonesDirty = true
        }
        draftZonePoints = []
    }

    SlamMapView {
        id:                 mapView
        anchors.fill:       parent
        draftMission:       root.draftMission
        draftZones:         root.draftZones
        draftZonePoints:    root.draftZonePoints

        onMapClicked: (x, y) => {
            switch (toolMode) {
            case "goto":
                pendingGoal = { x: x, y: y }
                break
            case "waypoint":
                var m = root.draftMission.slice()
                m.push({ x: x, y: y, z: m.length ? m[m.length - 1].z : root.defaultAltitude, hold: 0, name: "WP" + (m.length + 1) })
                root.draftMission = m
                root.missionDirty = true
                break
            case "nogo":
                var pts = root.draftZonePoints.slice()
                if (pts.length >= 3) {
                    var first = toScreen(pts[0].x, pts[0].y), here = toScreen(x, y)
                    if (Math.hypot(first.x - here.x, first.y - here.y) < ScreenTools.defaultFontPixelHeight) {
                        root.finishZone()
                        return
                    }
                }
                pts.push({ x: x, y: y })
                root.draftZonePoints = pts
                break
            case "relocalize":
                relocalizePoint = { x: x, y: y }
                break
            }
        }
    }

    // ---- Left tool strip (same control as the Fly view) -------------------
    ToolStrip {
        id:                 toolStrip
        anchors.left:       parent.left
        anchors.top:        parent.top
        anchors.margins:    _margin
        z:                  1
        maxHeight:          parent.height - (_margin * 2)

        ToolStripActionList {
            id: toolActions
            model: [
                ToolStripAction {
                    text:           qsTr("Go To")
                    iconSource:     "/qmlimages/crossHair.svg"
                    checkable:      true
                    onTriggered:    root.setTool("goto")
                    id:             gotoAction
                },
                ToolStripAction {
                    text:           qsTr("Waypoint")
                    iconSource:     "/res/waypoint.svg"
                    checkable:      true
                    onTriggered:    root.setTool("waypoint")
                    id:             waypointAction
                },
                ToolStripAction {
                    text:           qsTr("No-Go")
                    iconSource:     "/res/GeoFence.svg"
                    checkable:      true
                    onTriggered:    root.setTool("nogo")
                    id:             nogoAction
                },
                ToolStripAction {
                    text:           qsTr("Reloc")
                    iconSource:     "/qmlimages/MapCenter.svg"
                    checkable:      true
                    onTriggered:    root.setTool("relocalize")
                    id:             relocAction
                },
                ToolStripAction {
                    text:           qsTr("Center")
                    iconSource:     "/qmlimages/MapCenter.svg"
                    onTriggered:    mapView.centerOnDrone()
                },
                ToolStripAction {
                    text:           qsTr("Fit")
                    iconSource:     "/qmlimages/MapDrawShape.svg"
                    onTriggered:    mapView.fitMap()
                }
            ]
        }
        model: toolActions.model
    }

    // Keep tool-strip buttons in sync with the active tool (same pattern as QGC's Plan view)
    Binding { target: gotoAction;     property: "checked"; value: mapView.toolMode === "goto" }
    Binding { target: waypointAction; property: "checked"; value: mapView.toolMode === "waypoint" }
    Binding { target: nogoAction;     property: "checked"; value: mapView.toolMode === "nogo" }
    Binding { target: relocAction;    property: "checked"; value: mapView.toolMode === "relocalize" }

    // ---- Top status strip ---------------------------------------------------
    Rectangle {
        id:                     statusBar
        anchors.top:            parent.top
        anchors.topMargin:      _margin
        anchors.left:           toolStrip.right
        anchors.leftMargin:     _margin
        anchors.right:          sidePanel.left
        anchors.rightMargin:    _margin
        height:                 statusRow.implicitHeight + _margin
        radius:                 ScreenTools.defaultBorderRadius
        color:                  qgcPal.windowTransparent

        RowLayout {
            id:                 statusRow
            anchors.fill:       parent
            anchors.margins:    _margin / 2
            spacing:            _margin * 1.5

            Rectangle {
                width:  ScreenTools.defaultFontPixelHeight * 0.8
                height: width
                radius: width / 2
                color:  !SlamLink.connected ? qgcPal.colorGrey
                        : (SlamLink.healthState === 0 ? qgcPal.colorGreen : (SlamLink.healthState === 1 ? qgcPal.colorOrange : qgcPal.colorRed))
            }
            QGCLabel {
                text: !SlamLink.connected ? SlamLink.statusText
                      : [qsTr("SLAM tracking"), qsTr("SLAM degraded"), qsTr("SLAM lost")][SlamLink.healthState]
                        + (SlamLink.healthReason ? " · " + SlamLink.healthReason : "")
                font.bold: true
            }
            QGCLabel {
                Layout.fillWidth:   true
                elide:              Text.ElideRight
                text:               SlamLink.navMessage
                visible:            SlamLink.connected
            }
            QGCLabel {
                text: SlamLink.hasPose ? qsTr("x %1  y %2  z %3 m").arg(SlamLink.poseX.toFixed(1)).arg(SlamLink.poseY.toFixed(1)).arg(SlamLink.poseZ.toFixed(1)) : ""
                font.family: ScreenTools.fixedFontFamily
            }
        }
    }

    // Last command result (toast)
    Rectangle {
        id:                         toast
        anchors.horizontalCenter:   mapView.horizontalCenter
        anchors.top:                statusBar.bottom
        anchors.topMargin:          _margin
        width:                      toastLabel.implicitWidth + _margin * 2
        height:                     toastLabel.implicitHeight + _margin
        radius:                     ScreenTools.defaultBorderRadius
        color:                      SlamLink.lastMessageOk ? qgcPal.windowShade : qgcPal.alertBackground
        border.color:               SlamLink.lastMessageOk ? qgcPal.groupBorder : qgcPal.alertBorder
        visible:                    false
        z:                          2

        QGCLabel {
            id:                 toastLabel
            anchors.centerIn:   parent
            text:               SlamLink.lastMessage
            color:              SlamLink.lastMessageOk ? qgcPal.text : qgcPal.alertText
        }
        Timer { id: toastTimer; interval: 4000; onTriggered: toast.visible = false }
        Connections {
            target: SlamLink
            function onLastMessageChanged() { toast.visible = SlamLink.lastMessage !== ""; toastTimer.restart() }
        }
    }

    // ---- Go-to confirmation (like QGC's guided action confirm) -------------
    Rectangle {
        id:                         gotoConfirm
        anchors.horizontalCenter:   mapView.horizontalCenter
        anchors.bottom:             safeActions.top
        anchors.bottomMargin:       _margin
        width:                      gotoLayout.implicitWidth + _margin * 2
        height:                     gotoLayout.implicitHeight + _margin * 2
        radius:                     ScreenTools.defaultBorderRadius
        color:                      qgcPal.windowShade
        border.color:               qgcPal.colorOrange
        visible:                    mapView.pendingGoal !== null
        z:                          2

        RowLayout {
            id:                 gotoLayout
            anchors.centerIn:   parent
            spacing:            _margin

            QGCLabel {
                text: mapView.pendingGoal ? qsTr("Go to %1, %2").arg(mapView.pendingGoal.x.toFixed(1)).arg(mapView.pendingGoal.y.toFixed(1)) : ""
                font.bold: true
            }
            QGCLabel { text: qsTr("Alt") }
            QGCTextField {
                id:                     gotoAlt
                Layout.preferredWidth:  ScreenTools.defaultFontPixelWidth * 7
                text:                   (SlamLink.hasPose ? Math.max(SlamLink.poseZ, 0.5) : root.defaultAltitude).toFixed(1)
                inputMethodHints:       Qt.ImhFormattedNumbersOnly
                unitsLabel:             "m"
                showUnits:              true
            }
            QGCButton {
                text:       qsTr("Cancel")
                onClicked:  mapView.pendingGoal = null
            }
            QGCButton {
                text:       qsTr("Fly There")
                primary:    true
                enabled:    SlamLink.connected && SlamLink.healthState !== 2
                onClicked: {
                    SlamLink.goTo(mapView.pendingGoal.x, mapView.pendingGoal.y, parseFloat(gotoAlt.text))
                    mapView.pendingGoal = null
                }
            }
        }
    }

    // ---- Safe actions (MAVLink via QGC, work even if the SLAM link is down) --
    Rectangle {
        id:                     safeActions
        anchors.bottom:         parent.bottom
        anchors.bottomMargin:   _margin
        anchors.horizontalCenter: mapView.horizontalCenter
        width:                  safeRow.implicitWidth + _margin * 2
        height:                 safeRow.implicitHeight + _margin
        radius:                 ScreenTools.defaultBorderRadius
        color:                  qgcPal.windowTransparent
        z:                      1

        RowLayout {
            id:                 safeRow
            anchors.centerIn:   parent
            spacing:            _margin

            QGCButton {
                text:       SlamLink.navMode === "paused" ? qsTr("Resume") : qsTr("Pause")
                enabled:    SlamLink.connected && SlamLink.navMode !== "idle"
                onClicked:  SlamLink.navMode === "paused" ? SlamLink.resume() : SlamLink.pause()
            }
            QGCButton {
                text:       qsTr("Hold")
                enabled:    _activeVehicle && _activeVehicle.armed
                onClicked: {
                    if (SlamLink.navMode !== "idle") SlamLink.cancel()
                    else _activeVehicle.pauseVehicle()
                }
            }
            QGCButton {
                text:       qsTr("Return via Explored Path")
                enabled:    SlamLink.connected && SlamLink.trail.length > 1
                onClicked: QGroundControl.showMessageDialog(root, qsTr("Return via Explored Path"),
                                qsTr("Fly back to the start along the path already flown?"),
                                Dialog.Yes | Dialog.Cancel, function() { SlamLink.returnViaExplored() })
            }
            QGCButton {
                text:       qsTr("RTL")
                enabled:    _activeVehicle && _activeVehicle.armed
                onClicked: QGroundControl.showMessageDialog(root, qsTr("Return to Launch"),
                                qsTr("PX4 will fly straight back to launch using the SLAM position. Obstacles are NOT avoided. Continue?"),
                                Dialog.Yes | Dialog.Cancel, function() { _activeVehicle.guidedModeRTL(false) })
            }
            QGCButton {
                text:           qsTr("Land")
                enabled:        _activeVehicle && _activeVehicle.armed
                backgroundColor: qgcPal.colorRed
                textColor:      "white"
                onClicked: QGroundControl.showMessageDialog(root, qsTr("Land"),
                                qsTr("Land now at the current position?"),
                                Dialog.Yes | Dialog.Cancel, function() { SlamLink.cancel(); _activeVehicle.guidedModeLand() })
            }
        }
    }

    // ---- Right panel ----------------------------------------------------------
    SlamSidePanel {
        id:                 sidePanel
        anchors.top:        parent.top
        anchors.right:      parent.right
        anchors.bottom:     parent.bottom
        anchors.margins:    _margin
        width:              _panelWidth
        view:               root
        mapView:            mapView
    }
}
