import QtQuick
import QtQuick.Controls
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

import Peryton.Slam

// Right-hand panel of the SLAM view: Navigate / Mission / No-Go / Maps / Link
Rectangle {
    id:     root
    color:  qgcPal.windowShade
    radius: ScreenTools.defaultBorderRadius

    property var view           ///< SlamView (owns the drafts)
    property var mapView        ///< SlamMapView
    property alias currentTab:  tabBar.currentIndex

    property real _margin:      ScreenTools.defaultFontPixelWidth
    property real _fieldWidth:  ScreenTools.defaultFontPixelWidth * 8

    QGCPalette { id: qgcPal; colorGroupEnabled: enabled }

    ColumnLayout {
        anchors.fill:       parent
        anchors.margins:    _margin
        spacing:            _margin

        QGCTabBar {
            id:                 tabBar
            Layout.fillWidth:   true
            QGCTabButton { text: qsTr("Navigate") }
            QGCTabButton { text: qsTr("Mission") }
            QGCTabButton { text: qsTr("No-Go") }
            QGCTabButton { text: qsTr("Maps") }
            QGCTabButton { text: qsTr("Link") }
        }

        StackLayout {
            Layout.fillWidth:   true
            Layout.fillHeight:  true
            currentIndex:       tabBar.currentIndex

            // ---------------- Navigate ----------------
            QGCFlickable {
                contentHeight:  navCol.implicitHeight
                clip:           true

                ColumnLayout {
                    id:     navCol
                    width:  parent.width
                    spacing: _margin

                    SettingsGroupLayout {
                        Layout.fillWidth:   true
                        heading:            qsTr("Localization")

                        LabelledLabel {
                            label:      qsTr("State")
                            labelText:  SlamLink.connected ? [qsTr("Good"), qsTr("Degraded"), qsTr("Lost")][SlamLink.healthState] : qsTr("No link")
                        }
                        LabelledLabel {
                            label:      qsTr("Reason")
                            labelText:  SlamLink.healthReason || "–"
                        }
                        LabelledLabel {
                            label:      qsTr("Tracked features")
                            labelText:  SlamLink.trackedFeatures >= 0 ? SlamLink.trackedFeatures : "–"
                        }
                        LabelledLabel {
                            label:      qsTr("Position uncertainty")
                            labelText:  isNaN(SlamLink.positionStd) ? "–" : (SlamLink.positionStd * 100).toFixed(0) + " cm"
                        }
                        LabelledLabel {
                            label:      qsTr("Odometry rate")
                            labelText:  SlamLink.odomRate.toFixed(0) + " Hz"
                        }
                    }

                    SettingsGroupLayout {
                        Layout.fillWidth:   true
                        heading:            qsTr("Navigation")

                        LabelledLabel {
                            label:      qsTr("Mode")
                            labelText:  SlamLink.navMode
                        }
                        QGCLabel {
                            Layout.fillWidth:   true
                            wrapMode:           Text.WordWrap
                            text:               SlamLink.navMessage
                        }
                        QGCLabel {
                            Layout.fillWidth:   true
                            wrapMode:           Text.WordWrap
                            font.pointSize:     ScreenTools.smallFontPointSize
                            text:               qsTr("Use Go To on the toolstrip and click the map. Take off from the Fly view first.")
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            QGCButton {
                                Layout.fillWidth:   true
                                text:               qsTr("Cancel")
                                enabled:            SlamLink.connected && SlamLink.navMode !== "idle"
                                onClicked:          SlamLink.cancel()
                            }
                            QGCButton {
                                Layout.fillWidth:   true
                                text:               qsTr("Start Mission")
                                primary:            true
                                enabled:            SlamLink.connected && SlamLink.mission.length > 0 && !view.missionDirty
                                onClicked:          SlamLink.startMission()
                            }
                        }
                    }
                }
            }

            // ---------------- Mission ----------------
            ColumnLayout {
                spacing: _margin

                QGCLabel {
                    Layout.fillWidth:   true
                    wrapMode:           Text.WordWrap
                    text:               view.draftMission.length === 0
                                        ? qsTr("Pick Waypoint on the toolstrip and click the map to add waypoints.")
                                        : (view.missionDirty ? qsTr("Edited: send to the drone before starting.") : qsTr("Mission is on the drone."))
                    color:              view.missionDirty ? qgcPal.warningText : qgcPal.text
                }

                QGCListView {
                    Layout.fillWidth:   true
                    Layout.fillHeight:  true
                    spacing:            _margin / 2
                    clip:               true
                    model:              view.draftMission

                    delegate: Rectangle {
                        width:  ListView.view.width
                        height: wpRow.implicitHeight + _margin
                        radius: ScreenTools.defaultBorderRadius
                        color:  (SlamLink.navMode === "mission" && SlamLink.waypointIndex === index) ? qgcPal.buttonHighlight : qgcPal.windowShadeDark

                        function _update(field, value) {
                            var m = view.draftMission.slice()
                            var wp = Object.assign({}, m[index])
                            wp[field] = value
                            m[index] = wp
                            view.draftMission = m
                            view.missionDirty = true
                        }

                        RowLayout {
                            id:                 wpRow
                            anchors.fill:       parent
                            anchors.margins:    _margin / 2
                            spacing:            _margin / 2

                            QGCLabel {
                                text:                   index + 1
                                font.bold:              true
                                Layout.preferredWidth:  ScreenTools.defaultFontPixelWidth * 2
                            }
                            QGCLabel {
                                Layout.fillWidth:   true
                                text:               modelData.x.toFixed(1) + ", " + modelData.y.toFixed(1)
                                font.family:        ScreenTools.fixedFontFamily
                            }
                            QGCTextField {
                                Layout.preferredWidth:  _fieldWidth
                                text:                   modelData.z.toFixed(1)
                                unitsLabel:             "m"
                                showUnits:              true
                                inputMethodHints:       Qt.ImhFormattedNumbersOnly
                                onEditingFinished: {
                                    var v = parseFloat(text)
                                    if (!isNaN(v) && v >= 0.3 && v <= 120) parent.parent._update("z", v)
                                }
                            }
                            QGCTextField {
                                Layout.preferredWidth:  _fieldWidth
                                text:                   modelData.hold.toFixed(0)
                                unitsLabel:             "s"
                                showUnits:              true
                                inputMethodHints:       Qt.ImhDigitsOnly
                                onEditingFinished: {
                                    var v = parseFloat(text)
                                    if (!isNaN(v) && v >= 0) parent.parent._update("hold", v)
                                }
                            }
                            QGCColoredImage {
                                Layout.preferredWidth:  ScreenTools.defaultFontPixelHeight
                                Layout.preferredHeight: ScreenTools.defaultFontPixelHeight
                                source:                 "/res/TrashDelete.svg"
                                color:                  qgcPal.text
                                QGCMouseArea {
                                    anchors.fill: parent
                                    onClicked: {
                                        var m = view.draftMission.slice()
                                        m.splice(index, 1)
                                        view.draftMission = m
                                        view.missionDirty = true
                                    }
                                }
                            }
                        }
                    }
                }

                RowLayout {
                    Layout.fillWidth: true
                    QGCButton {
                        Layout.fillWidth:   true
                        text:               qsTr("Clear")
                        enabled:            view.draftMission.length > 0
                        onClicked:          { view.draftMission = []; view.missionDirty = true }
                    }
                    QGCButton {
                        Layout.fillWidth:   true
                        text:               qsTr("Send to Drone")
                        enabled:            SlamLink.connected && view.draftMission.length > 0 && view.missionDirty
                        onClicked:          SlamLink.setMission(view.draftMission)
                    }
                }
                QGCButton {
                    Layout.fillWidth:   true
                    text:               qsTr("Start Mission")
                    primary:            true
                    enabled:            SlamLink.connected && SlamLink.mission.length > 0 && !view.missionDirty
                    onClicked:          SlamLink.startMission()
                }
            }

            // ---------------- No-Go ----------------
            ColumnLayout {
                spacing: _margin

                QGCLabel {
                    Layout.fillWidth:   true
                    wrapMode:           Text.WordWrap
                    text:               mapView.toolMode === "nogo"
                                        ? qsTr("Click the map to add corners. Click the first corner (or Finish) to close the zone.")
                                        : qsTr("Pick No-Go on the toolstrip to draw a zone the drone must never enter. Zones are also used for path planning.")
                }
                QGCButton {
                    Layout.fillWidth:   true
                    text:               qsTr("Finish Zone (%1 corners)").arg(view.draftZonePoints.length)
                    visible:            mapView.toolMode === "nogo"
                    enabled:            view.draftZonePoints.length >= 3
                    onClicked:          view.finishZone()
                }

                QGCListView {
                    Layout.fillWidth:   true
                    Layout.fillHeight:  true
                    spacing:            _margin / 2
                    clip:               true
                    model:              view.draftZones

                    delegate: Rectangle {
                        width:  ListView.view.width
                        height: zoneCol.implicitHeight + _margin
                        radius: ScreenTools.defaultBorderRadius
                        color:  qgcPal.windowShadeDark

                        function _update(field, value) {
                            var zs = view.draftZones.slice()
                            var z = Object.assign({}, zs[index])
                            z[field] = value
                            zs[index] = z
                            view.draftZones = zs
                            view.zonesDirty = true
                        }

                        ColumnLayout {
                            id:                 zoneCol
                            anchors.fill:       parent
                            anchors.margins:    _margin / 2
                            spacing:            _margin / 2

                            RowLayout {
                                Layout.fillWidth: true
                                QGCTextField {
                                    Layout.fillWidth:   true
                                    text:               modelData.name
                                    onEditingFinished:  parent.parent.parent._update("name", text)
                                }
                                QGCColoredImage {
                                    Layout.preferredWidth:  ScreenTools.defaultFontPixelHeight
                                    Layout.preferredHeight: ScreenTools.defaultFontPixelHeight
                                    source:                 "/res/TrashDelete.svg"
                                    color:                  qgcPal.text
                                    QGCMouseArea {
                                        anchors.fill: parent
                                        onClicked: {
                                            var zs = view.draftZones.slice()
                                            zs.splice(index, 1)
                                            view.draftZones = zs
                                            view.zonesDirty = true
                                        }
                                    }
                                }
                            }
                            RowLayout {
                                Layout.fillWidth: true
                                QGCCheckBox {
                                    id:         allHeights
                                    text:       qsTr("All heights")
                                    checked:    modelData.zmin <= -1000 && modelData.zmax >= 1000
                                    onClicked: {
                                        if (checked) { parent.parent.parent._update("zmin", -100000); parent.parent.parent._update("zmax", 100000) }
                                        else         { parent.parent.parent._update("zmin", 0);       parent.parent.parent._update("zmax", 3) }
                                    }
                                }
                                Item { Layout.fillWidth: true }
                                QGCTextField {
                                    Layout.preferredWidth:  _fieldWidth
                                    visible:                !allHeights.checked
                                    text:                   modelData.zmin.toFixed(1)
                                    unitsLabel:             "m"
                                    showUnits:              true
                                    onEditingFinished:      { var v = parseFloat(text); if (!isNaN(v)) parent.parent.parent._update("zmin", v) }
                                }
                                QGCLabel { text: "–"; visible: !allHeights.checked }
                                QGCTextField {
                                    Layout.preferredWidth:  _fieldWidth
                                    visible:                !allHeights.checked
                                    text:                   modelData.zmax.toFixed(1)
                                    unitsLabel:             "m"
                                    showUnits:              true
                                    onEditingFinished:      { var v = parseFloat(text); if (!isNaN(v)) parent.parent.parent._update("zmax", v) }
                                }
                            }
                        }
                    }
                }

                QGCButton {
                    Layout.fillWidth:   true
                    text:               qsTr("Send Zones to Drone")
                    primary:            view.zonesDirty
                    enabled:            SlamLink.connected && view.zonesDirty
                    onClicked:          SlamLink.setNoGoZones(view.draftZones)
                }
            }

            // ---------------- Maps ----------------
            ColumnLayout {
                spacing: _margin

                SettingsGroupLayout {
                    Layout.fillWidth:   true
                    heading:            qsTr("Save current site")
                    headingDescription: qsTr("Saves the map, no-go zones and mission on the drone.")

                    RowLayout {
                        Layout.fillWidth: true
                        QGCTextField {
                            id:                 mapName
                            Layout.fillWidth:   true
                            placeholderText:    qsTr("Site name")
                            text:               SlamLink.activeMap
                        }
                        QGCButton {
                            text:       qsTr("Save")
                            enabled:    SlamLink.connected && SlamLink.hasMap && mapName.text.trim() !== ""
                            onClicked:  SlamLink.saveMap(mapName.text.trim())
                        }
                    }
                }

                SettingsGroupLayout {
                    Layout.fillWidth:   true
                    heading:            qsTr("Relocalize")
                    headingDescription: qsTr("After loading a site, pick Reloc on the toolstrip, click where the drone is, then confirm.")

                    LabelledLabel {
                        label:      qsTr("Point")
                        labelText:  mapView.relocalizePoint ? mapView.relocalizePoint.x.toFixed(1) + ", " + mapView.relocalizePoint.y.toFixed(1) : qsTr("not set")
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        QGCLabel { text: qsTr("Heading") }
                        QGCTextField {
                            id:                     relocYaw
                            Layout.preferredWidth:  _fieldWidth
                            text:                   SlamLink.hasPose ? SlamLink.poseYaw.toFixed(0) : "0"
                            unitsLabel:             "°"
                            showUnits:              true
                        }
                        Item { Layout.fillWidth: true }
                        QGCButton {
                            text:       qsTr("Relocalize")
                            enabled:    SlamLink.connected && mapView.relocalizePoint !== null
                            onClicked: {
                                SlamLink.relocalize(mapView.relocalizePoint.x, mapView.relocalizePoint.y, parseFloat(relocYaw.text) || 0)
                                mapView.relocalizePoint = null
                                mapView.toolMode = ""
                            }
                        }
                    }
                }

                QGCLabel {
                    text:       qsTr("Saved sites")
                    font.bold:  true
                }
                QGCListView {
                    Layout.fillWidth:   true
                    Layout.fillHeight:  true
                    spacing:            _margin / 2
                    clip:               true
                    model:              SlamLink.savedMaps

                    delegate: Rectangle {
                        width:  ListView.view.width
                        height: mapRow.implicitHeight + _margin
                        radius: ScreenTools.defaultBorderRadius
                        color:  modelData.name === SlamLink.activeMap ? qgcPal.buttonHighlight : qgcPal.windowShadeDark

                        RowLayout {
                            id:                 mapRow
                            anchors.fill:       parent
                            anchors.margins:    _margin / 2
                            ColumnLayout {
                                Layout.fillWidth:   true
                                spacing:            0
                                QGCLabel { text: modelData.name; font.bold: true }
                                QGCLabel { text: modelData.saved + " · " + modelData.size_kb + " KB"; font.pointSize: ScreenTools.smallFontPointSize }
                            }
                            QGCButton {
                                text:       qsTr("Load")
                                enabled:    SlamLink.connected
                                onClicked: QGroundControl.showMessageDialog(root, qsTr("Load Site"),
                                                qsTr("Load '%1'? Its no-go zones and mission replace the current ones on the drone.").arg(modelData.name),
                                                Dialog.Yes | Dialog.Cancel, function() { SlamLink.loadMap(modelData.name) })
                            }
                        }
                    }
                }
                QGCButton {
                    Layout.fillWidth:   true
                    text:               qsTr("Refresh")
                    enabled:            SlamLink.connected
                    onClicked:          SlamLink.listMaps()
                }
            }

            // ---------------- Link ----------------
            ColumnLayout {
                spacing: _margin

                SettingsGroupLayout {
                    Layout.fillWidth:   true
                    heading:            qsTr("Drone SLAM link")
                    headingDescription: qsTr("Companion computer running peryton_nav (gcs_bridge).")

                    RowLayout {
                        Layout.fillWidth: true
                        QGCLabel { text: qsTr("Address"); Layout.fillWidth: true }
                        QGCTextField {
                            id:                     hostField
                            Layout.preferredWidth:  ScreenTools.defaultFontPixelWidth * 18
                            text:                   SlamLink.host
                            onEditingFinished:      SlamLink.host = text
                        }
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        QGCLabel { text: qsTr("Port"); Layout.fillWidth: true }
                        QGCTextField {
                            id:                     portField
                            Layout.preferredWidth:  ScreenTools.defaultFontPixelWidth * 10
                            text:                   SlamLink.port
                            inputMethodHints:       Qt.ImhDigitsOnly
                            onEditingFinished:      SlamLink.port = parseInt(text)
                        }
                    }
                    QGCCheckBox {
                        text:       qsTr("Connect automatically on start")
                        checked:    SlamLink.autoConnect
                        onClicked:  SlamLink.autoConnect = checked
                    }
                    LabelledLabel {
                        label:      qsTr("Status")
                        labelText:  SlamLink.statusText
                    }
                    RowLayout {
                        Layout.fillWidth: true
                        QGCButton {
                            Layout.fillWidth:   true
                            text:               qsTr("Connect")
                            primary:            !SlamLink.connected
                            onClicked: {
                                SlamLink.host = hostField.text
                                SlamLink.port = parseInt(portField.text)
                                SlamLink.connectToDrone()
                            }
                        }
                        QGCButton {
                            Layout.fillWidth:   true
                            text:               qsTr("Disconnect")
                            onClicked:          SlamLink.disconnectFromDrone()
                        }
                    }
                }
            }
        }
    }
}
