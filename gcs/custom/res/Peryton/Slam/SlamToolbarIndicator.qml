import QtQuick
import QtQuick.Layouts

import QGroundControl
import QGroundControl.Controls

import Peryton.Slam

// Toolbar indicator next to QGC's GPS / battery indicators: SLAM health at a glance.
Item {
    id:             control
    width:          indicatorRow.width
    anchors.top:    parent.top
    anchors.bottom: parent.bottom

    property bool showIndicator: true

    QGCPalette { id: qgcPal }

    property color _stateColor: !SlamLink.connected ? qgcPal.colorGrey
                                : (SlamLink.healthState === 0 ? qgcPal.colorGreen
                                : (SlamLink.healthState === 1 ? qgcPal.colorOrange : qgcPal.colorRed))

    Row {
        id:             indicatorRow
        anchors.top:    parent.top
        anchors.bottom: parent.bottom
        spacing:        ScreenTools.defaultFontPixelWidth / 2

        QGCColoredImage {
            width:              height
            anchors.top:        parent.top
            anchors.bottom:     parent.bottom
            source:             "/Peryton/img/Slam.svg"
            fillMode:           Image.PreserveAspectFit
            sourceSize.height:  height
            color:              control._stateColor
        }

        Column {
            anchors.verticalCenter: parent.verticalCenter
            spacing:                0
            QGCLabel {
                text:   qsTr("SLAM")
                color:  qgcPal.text
                font.pointSize: ScreenTools.smallFontPointSize
            }
            QGCLabel {
                text:   !SlamLink.connected ? qsTr("Off") : [qsTr("Good"), qsTr("Weak"), qsTr("Lost")][SlamLink.healthState]
                color:  control._stateColor
            }
        }
    }

    MouseArea {
        anchors.fill:   parent
        onClicked:      mainWindow.showIndicatorDrawer(slamIndicatorPage, control)
    }

    Component {
        id: slamIndicatorPage

        ToolIndicatorPage {
            contentComponent: Component {
                ColumnLayout {
                    spacing: ScreenTools.defaultFontPixelHeight / 2

                    SettingsGroupLayout {
                        heading: qsTr("SLAM Localization")

                        LabelledLabel { label: qsTr("Link");      labelText: SlamLink.statusText }
                        LabelledLabel { label: qsTr("State");     labelText: SlamLink.connected ? [qsTr("Good"), qsTr("Degraded"), qsTr("Lost")][SlamLink.healthState] : "–" }
                        LabelledLabel { label: qsTr("Reason");    labelText: SlamLink.healthReason || "–" }
                        LabelledLabel { label: qsTr("Features");  labelText: SlamLink.trackedFeatures >= 0 ? SlamLink.trackedFeatures : "–" }
                        LabelledLabel { label: qsTr("Uncertainty"); labelText: isNaN(SlamLink.positionStd) ? "–" : (SlamLink.positionStd * 100).toFixed(0) + " cm" }
                        LabelledLabel { label: qsTr("Navigation"); labelText: SlamLink.navMessage || SlamLink.navMode }
                    }

                    QGCButton {
                        Layout.fillWidth:   true
                        text:               qsTr("Open SLAM View")
                        primary:            true
                        onClicked: {
                            mainWindow.closeIndicatorDrawer()
                            mainWindow.showTool(qsTr("SLAM"), "qrc:/qml/Peryton/Slam/SlamView.qml", "/Peryton/img/Slam.svg")
                        }
                    }
                }
            }
        }
    }
}
