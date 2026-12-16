import QtQuick

import QGroundControl
import QGroundControl.Controls

import Peryton.Slam

// 2D map in the SLAM frame (metres, x east / y north). Draws the occupancy map, explored trail,
// planned path, mission, no-go zones and the drone. Pan by dragging, zoom with wheel or pinch.
Item {
    id: root
    clip: true

    // Draft data owned by SlamView (shown while editing, before sending to the drone)
    property var    draftMission:   []
    property var    draftZones:     []
    property var    draftZonePoints: []
    property var    pendingGoal:    null      // {x, y}
    property var    relocalizePoint: null     // {x, y}
    property string toolMode:       ""        // "", goto, waypoint, nogo, relocalize
    property bool   followDrone:    true

    // View transform
    property real viewX:  0                   // map-frame point at the centre of the view
    property real viewY:  0
    property real scale:  40                  // pixels per metre
    readonly property real minScale: 2
    readonly property real maxScale: 400

    signal mapClicked(real x, real y)

    QGCPalette { id: qgcPal; colorGroupEnabled: true }

    function toScreen(x, y) { return Qt.point(width / 2 + (x - viewX) * scale, height / 2 - (y - viewY) * scale) }
    function toWorld(px, py) { return Qt.point(viewX + (px - width / 2) / scale, viewY - (py - height / 2) / scale) }

    function centerOnDrone() {
        if (SlamLink.hasPose) {
            viewX = SlamLink.poseX
            viewY = SlamLink.poseY
        }
        followDrone = true
    }

    function fitMap() {
        if (!SlamLink.hasMap) {
            centerOnDrone()
            return
        }
        var w = SlamLink.mapWidth * SlamLink.mapResolution
        var h = SlamLink.mapHeight * SlamLink.mapResolution
        viewX = SlamLink.mapOriginX + w / 2
        viewY = SlamLink.mapOriginY + h / 2
        scale = Math.max(minScale, Math.min(maxScale, 0.9 * Math.min(width / w, height / h)))
        followDrone = false
    }

    function zoomAt(px, py, factor) {
        var before = toWorld(px, py)
        scale = Math.max(minScale, Math.min(maxScale, scale * factor))
        var after = toWorld(px, py)
        viewX += before.x - after.x
        viewY += before.y - after.y
        followDrone = false
    }

    property bool _fittedOnce: false

    Connections {
        target: SlamLink
        function onMapChanged() {
            if (!root._fittedOnce && root.width > 0) {
                root._fittedOnce = true
                root.fitMap()
            }
        }
        function onStateChanged() {
            if (root.followDrone && SlamLink.hasPose) {
                var p = root.toScreen(SlamLink.poseX, SlamLink.poseY)
                var margin = Math.min(root.width, root.height) * 0.25
                if (p.x < margin || p.x > root.width - margin || p.y < margin || p.y > root.height - margin) {
                    root.viewX = SlamLink.poseX
                    root.viewY = SlamLink.poseY
                }
            }
            overlay.requestPaint()
        }
        function onTrailChanged()       { overlay.requestPaint() }
        function onPlannedPathChanged() { overlay.requestPaint() }
        function onNoGoZonesChanged()   { overlay.requestPaint() }
        function onMissionChanged()     { overlay.requestPaint() }
    }

    onViewXChanged:            overlay.requestPaint()
    onViewYChanged:            overlay.requestPaint()
    onScaleChanged:            overlay.requestPaint()
    onWidthChanged:            overlay.requestPaint()
    onHeightChanged:           overlay.requestPaint()
    onDraftMissionChanged:     overlay.requestPaint()
    onDraftZonesChanged:       overlay.requestPaint()
    onDraftZonePointsChanged:  overlay.requestPaint()
    onPendingGoalChanged:      overlay.requestPaint()
    onRelocalizePointChanged:  overlay.requestPaint()

    Rectangle {
        anchors.fill:   parent
        color:          "#3A414A"       // matches "unknown" in the map image
    }

    // Metre grid, so the view is useful before any map arrives
    Canvas {
        id:             grid
        anchors.fill:   parent
        property real step: root.scale >= 20 ? 1 : (root.scale >= 4 ? 5 : 25)
        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            ctx.strokeStyle = Qt.rgba(1, 1, 1, 0.06)
            ctx.lineWidth = 1
            var tl = root.toWorld(0, 0), br = root.toWorld(width, height)
            for (var x = Math.floor(tl.x / step) * step; x <= br.x; x += step) {
                var sx = root.toScreen(x, 0).x
                ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, height); ctx.stroke()
            }
            for (var y = Math.floor(br.y / step) * step; y <= tl.y; y += step) {
                var sy = root.toScreen(0, y).y
                ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(width, sy); ctx.stroke()
            }
        }
        Connections {
            target: root
            function onViewXChanged() { grid.requestPaint() }
            function onViewYChanged() { grid.requestPaint() }
            function onScaleChanged() { grid.requestPaint() }
        }
    }

    Image {
        id:         mapImage
        visible:    SlamLink.hasMap
        source:     SlamLink.hasMap ? "image://slammap/" + SlamLink.mapRevision : ""
        cache:      false
        smooth:     root.scale < 30
        mipmap:     false
        property point topLeft: root.toScreen(SlamLink.mapOriginX, SlamLink.mapOriginY + SlamLink.mapHeight * SlamLink.mapResolution)
        x:          topLeft.x
        y:          topLeft.y
        width:      SlamLink.mapWidth * SlamLink.mapResolution * root.scale
        height:     SlamLink.mapHeight * SlamLink.mapResolution * root.scale
    }

    Canvas {
        id:             overlay
        anchors.fill:   parent

        function poly(ctx, pts, close) {
            if (pts.length === 0) return
            var p = root.toScreen(pts[0].x, pts[0].y)
            ctx.beginPath()
            ctx.moveTo(p.x, p.y)
            for (var i = 1; i < pts.length; i++) {
                p = root.toScreen(pts[i].x, pts[i].y)
                ctx.lineTo(p.x, p.y)
            }
            if (close) ctx.closePath()
        }

        function marker(ctx, x, y, label, fill, ring) {
            var p = root.toScreen(x, y)
            var r = ScreenTools.defaultFontPixelHeight * 0.75
            ctx.beginPath()
            ctx.arc(p.x, p.y, r, 0, 2 * Math.PI)
            ctx.fillStyle = fill
            ctx.fill()
            ctx.lineWidth = 2
            ctx.strokeStyle = ring
            ctx.stroke()
            ctx.fillStyle = "white"
            ctx.font = "bold " + Math.round(r) + "px sans-serif"
            ctx.textAlign = "center"
            ctx.textBaseline = "middle"
            ctx.fillText(label, p.x, p.y)
        }

        function crosshair(ctx, x, y, color) {
            var p = root.toScreen(x, y)
            var r = ScreenTools.defaultFontPixelHeight
            ctx.strokeStyle = color
            ctx.lineWidth = 2
            ctx.beginPath(); ctx.arc(p.x, p.y, r * 0.6, 0, 2 * Math.PI); ctx.stroke()
            ctx.beginPath()
            ctx.moveTo(p.x - r * 1.4, p.y); ctx.lineTo(p.x - r * 0.3, p.y)
            ctx.moveTo(p.x + r * 0.3, p.y); ctx.lineTo(p.x + r * 1.4, p.y)
            ctx.moveTo(p.x, p.y - r * 1.4); ctx.lineTo(p.x, p.y - r * 0.3)
            ctx.moveTo(p.x, p.y + r * 0.3); ctx.lineTo(p.x, p.y + r * 1.4)
            ctx.stroke()
        }

        onPaint: {
            var ctx = getContext("2d")
            ctx.reset()
            var i

            // No-go zones (sent + draft)
            var zones = root.draftZones
            for (i = 0; i < zones.length; i++) {
                poly(ctx, zones[i].points, true)
                ctx.fillStyle = Qt.rgba(1, 0.25, 0.25, 0.22)
                ctx.fill()
                ctx.setLineDash([6, 4])
                ctx.strokeStyle = qgcPal.colorRed
                ctx.lineWidth = 2
                ctx.stroke()
                ctx.setLineDash([])
                var c = root.toScreen(zones[i].points[0].x, zones[i].points[0].y)
                ctx.fillStyle = qgcPal.colorRed
                ctx.font = Math.round(ScreenTools.defaultFontPixelHeight * 0.8) + "px sans-serif"
                ctx.textAlign = "left"
                ctx.textBaseline = "bottom"
                ctx.fillText(zones[i].name, c.x + 4, c.y - 4)
            }
            if (root.draftZonePoints.length > 0) {
                poly(ctx, root.draftZonePoints, false)
                ctx.strokeStyle = qgcPal.colorRed
                ctx.lineWidth = 2
                ctx.stroke()
                for (i = 0; i < root.draftZonePoints.length; i++) {
                    var v = root.toScreen(root.draftZonePoints[i].x, root.draftZonePoints[i].y)
                    ctx.fillStyle = i === 0 ? "white" : qgcPal.colorRed
                    ctx.fillRect(v.x - 4, v.y - 4, 8, 8)
                }
            }

            // Explored trail
            if (SlamLink.trail.length > 1) {
                poly(ctx, SlamLink.trail, false)
                ctx.setLineDash([3, 5])
                ctx.strokeStyle = qgcPal.colorBlue
                ctx.lineWidth = 2
                ctx.stroke()
                ctx.setLineDash([])
            }

            // Mission
            var wps = root.draftMission
            if (wps.length > 0) {
                poly(ctx, wps, false)
                ctx.strokeStyle = qgcPal.mapMissionTrajectory
                ctx.lineWidth = 3
                ctx.stroke()
                for (i = 0; i < wps.length; i++) {
                    var active = SlamLink.navMode === "mission" && SlamLink.waypointIndex === i
                    marker(ctx, wps[i].x, wps[i].y, (i + 1).toString(),
                           active ? qgcPal.colorGreen : qgcPal.mapMissionTrajectory, "white")
                }
            }

            // Planned path
            if (SlamLink.plannedPath.length > 1) {
                poly(ctx, SlamLink.plannedPath, false)
                ctx.strokeStyle = qgcPal.colorGreen
                ctx.lineWidth = 3
                ctx.stroke()
            }

            if (root.pendingGoal) crosshair(ctx, root.pendingGoal.x, root.pendingGoal.y, qgcPal.colorOrange)
            if (SlamLink.hasTarget && SlamLink.navMode !== "idle") crosshair(ctx, SlamLink.targetX, SlamLink.targetY, qgcPal.colorGreen)
            if (root.relocalizePoint) crosshair(ctx, root.relocalizePoint.x, root.relocalizePoint.y, qgcPal.colorYellow)

            // Drone (arrow pointing along its heading)
            if (SlamLink.hasPose) {
                var d = root.toScreen(SlamLink.poseX, SlamLink.poseY)
                var s = ScreenTools.defaultFontPixelHeight * 1.1
                var a = -SlamLink.poseYaw * Math.PI / 180        // ENU yaw (CCW from east) -> canvas angle
                ctx.save()
                ctx.translate(d.x, d.y)
                ctx.rotate(a)
                ctx.beginPath()
                ctx.moveTo(s, 0)
                ctx.lineTo(-s * 0.7, -s * 0.65)
                ctx.lineTo(-s * 0.35, 0)
                ctx.lineTo(-s * 0.7, s * 0.65)
                ctx.closePath()
                ctx.fillStyle = SlamLink.healthState === 0 ? qgcPal.colorBlue
                              : (SlamLink.healthState === 1 ? qgcPal.colorOrange : qgcPal.colorRed)
                ctx.fill()
                ctx.lineWidth = 2
                ctx.strokeStyle = "white"
                ctx.stroke()
                ctx.restore()
            }
        }
    }

    PinchArea {
        anchors.fill: parent
        property real _startScale: 1
        onPinchStarted: _startScale = root.scale
        onPinchUpdated: (pinch) => {
            var target = Math.max(root.minScale, Math.min(root.maxScale, _startScale * pinch.scale))
            root.zoomAt(pinch.center.x, pinch.center.y, target / root.scale)
        }

        MouseArea {
            anchors.fill:       parent
            hoverEnabled:       true
            cursorShape:        root.toolMode !== "" ? Qt.CrossCursor : (pressed ? Qt.ClosedHandCursor : Qt.OpenHandCursor)
            property point _press
            property real  _pressViewX
            property real  _pressViewY
            property bool  _dragged: false

            onPressed: (mouse) => {
                _press = Qt.point(mouse.x, mouse.y)
                _pressViewX = root.viewX
                _pressViewY = root.viewY
                _dragged = false
            }
            onPositionChanged: (mouse) => {
                if (!pressed) {
                    var w = root.toWorld(mouse.x, mouse.y)
                    cursorLabel.text = w.x.toFixed(1) + ", " + w.y.toFixed(1) + " m"
                    return
                }
                var dx = mouse.x - _press.x, dy = mouse.y - _press.y
                if (!_dragged && Math.abs(dx) + Math.abs(dy) > ScreenTools.defaultFontPixelWidth) {
                    _dragged = true
                    root.followDrone = false
                }
                if (_dragged) {
                    root.viewX = _pressViewX - dx / root.scale
                    root.viewY = _pressViewY + dy / root.scale
                }
            }
            onClicked: (mouse) => {
                if (!_dragged) {
                    var w = root.toWorld(mouse.x, mouse.y)
                    root.mapClicked(w.x, w.y)
                }
            }
            onWheel: (wheel) => root.zoomAt(wheel.x, wheel.y, wheel.angleDelta.y > 0 ? 1.2 : 1 / 1.2)
        }
    }

    // Scale bar and cursor position (bottom-left, like QGC's map scale)
    Column {
        anchors.left:       parent.left
        anchors.bottom:     parent.bottom
        anchors.margins:    ScreenTools.defaultFontPixelWidth
        spacing:            2

        property real _barMetres: {
            var target = ScreenTools.defaultFontPixelWidth * 12 / root.scale
            var steps = [0.5, 1, 2, 5, 10, 20, 50, 100, 200]
            for (var i = 0; i < steps.length; i++) if (steps[i] >= target) return steps[i]
            return 500
        }

        Rectangle {
            width:  parent._barMetres * root.scale
            height: 3
            color:  "white"
        }
        QGCLabel {
            text:   parent._barMetres + " m"
            color:  "white"
            font.pointSize: ScreenTools.smallFontPointSize
        }
        QGCLabel {
            id:     cursorLabel
            color:  "white"
            font.pointSize: ScreenTools.smallFontPointSize
        }
    }
}
