// 3D flight replay scene (loaded by flight_3d.py). 1 unit = 1 m.
// Scene axes: +X = east, +Y = up, -Z = north. The rocket's own axes are the IMU axes
// (x = board right, y = nose, z = out of the board); its origin is at the tail.
import QtQuick
import QtQuick3D
import QtQuick3D.Helpers
import AFS 1.0

Item {
    id: root
    width: 1000
    height: 700

    // ---- set from Python ----------------------------------------------------------------
    property vector3d rocketPos: Qt.vector3d(0, 0, 0)
    property quaternion rocketRot: Qt.quaternion(1, 0, 0, 0)
    property vector3d rocketCenter: Qt.vector3d(0, 0.75, 0)
    property real rocketScale: 1
    property real rocketLength: 1.5
    property real rocketRadius: 0.05
    property bool burning: false
    property vector3d boardCamPos: Qt.vector3d(0.08, 1.1, 0.08)
    property quaternion boardCamRot: Qt.quaternion(1, 0, 0, 0)
    property vector3d overviewTarget: Qt.vector3d(0, 100, 0)
    property vector3d observerPos: Qt.vector3d(0, 1.7, 150)
    property bool terrainOn: false
    property url terrainTexture
    property real floorY: 0
    property bool showGrid: false
    property bool showFuture: true
    property bool showGroundTrack: true
    property real fogFar: 8000
    property string hud: ""
    property string notice: ""
    property string attribution: ""
    property real defaultChaseDist: 8
    property real defaultOverviewDist: 1500

    // ---- camera, driven by the mouse --------------------------------------------------------
    property int camMode: 0          // 0 chase, 1 overview, 2 ground observer, 3 onboard
    property real camYaw: 35
    property real camPitch: 12
    property real chaseDist: 8
    property real overviewDist: 1500
    property real obsZoom: 1
    property bool autoZoom: true

    readonly property real orbitDist: camMode === 1 ? overviewDist : chaseDist
    readonly property real obsDist: Math.max(1, rocketCenter.minus(observerPos).length())

    function resetCamera() {
        camYaw = 35
        camPitch = camMode === 1 ? 22 : 12
        chaseDist = defaultChaseDist
        overviewDist = defaultOverviewDist
        obsZoom = 1
    }

    function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)) }

    View3D {
        id: view
        anchors.fill: parent
        camera: root.camMode === 2 ? obsCam : root.camMode === 3 ? boardCam : orbitCam

        environment: SceneEnvironment {
            backgroundMode: SceneEnvironment.SkyBox
            lightProbe: Texture {
                textureData: ProceduralSkyTextureData {
                    skyTopColor: "#5a94da"
                    skyHorizonColor: "#c4d8ec"
                    skyCurve: 0.12
                    groundBottomColor: "#c4d8ec"
                    groundHorizonColor: "#c4d8ec"
                    sunLatitude: 38
                    sunLongitude: 200
                }
            }
            probeExposure: 1.0
            tonemapMode: SceneEnvironment.TonemapModeNone
            antialiasingMode: SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.High
            fog: Fog {
                enabled: true
                color: "#c4d8ec"
                depthEnabled: true
                depthNear: root.fogFar * 0.3
                depthFar: root.fogFar
                depthCurve: 1.0
                density: 0.9
            }
        }

        DirectionalLight {
            eulerRotation: Qt.vector3d(-40, 25, 0)
            brightness: 1.6
            ambientColor: "#383838"
        }

        // ---- ground ------------------------------------------------------------------------
        Model {   // blank floor (lowered under the terrain patch when terrain is loaded)
            source: "#Rectangle"
            y: root.floorY - 0.02
            eulerRotation.x: -90
            scale: Qt.vector3d(2000, 2000, 1)   // #Rectangle is 100 x 100 -> 200 km
            materials: PrincipledMaterial {
                baseColor: root.terrainOn ? "#7a8569" : "#a3ab95"
                roughness: 1
                specularAmount: 0
                metalness: 0
            }
        }
        InfiniteGrid {
            visible: root.showGrid && !root.terrainOn
            gridInterval: 10
        }
        Model {
            visible: root.terrainOn
            geometry: MeshGeometry { objectName: "terrainGeom" }
            materials: PrincipledMaterial {
                baseColorMap: Texture { source: root.terrainTexture; generateMipmaps: true; mipFilter: Texture.Linear }
                baseColor: "#c2c2c2"   // imagery is already lit; keep bright desert from clipping to white
                roughness: 1
                metalness: 0
                specularAmount: 0
                cullMode: Material.NoCulling
            }
        }

        // launch pad and rail
        Model {
            source: "#Cube"
            position: Qt.vector3d(0, 0.05, 0)
            scale: Qt.vector3d(0.02, 0.001, 0.02)
            materials: PrincipledMaterial { baseColor: "#9d9a94"; roughness: 0.9 }
        }
        Model {
            source: "#Cube"
            property real h: root.rocketLength * root.rocketScale * 1.35
            position: Qt.vector3d(-(root.rocketRadius * 1.6) * root.rocketScale, h / 2, 0)
            scale: Qt.vector3d(0.0004 * root.rocketScale, h / 100, 0.0004 * root.rocketScale)
            materials: PrincipledMaterial { baseColor: "#6d6f72"; metalness: 0.6; roughness: 0.4 }
        }

        // ---- flight path -------------------------------------------------------------------
        Model {
            visible: root.showFuture
            geometry: MeshGeometry { objectName: "futureGeom" }
            materials: DefaultMaterial {
                lighting: DefaultMaterial.NoLighting
                diffuseColor: "#ffffff"
                opacity: 0.5
                lineWidth: 2
            }
        }
        Model {
            geometry: MeshGeometry { objectName: "pathGeom" }
            materials: DefaultMaterial {
                lighting: DefaultMaterial.NoLighting
                vertexColorsEnabled: true
                lineWidth: 3
            }
        }
        Model {
            visible: root.showGroundTrack
            geometry: MeshGeometry { objectName: "groundGeom" }
            materials: DefaultMaterial {
                lighting: DefaultMaterial.NoLighting
                diffuseColor: "#1b1b1b"
                opacity: 0.6
                lineWidth: 2
            }
        }
        Model {
            visible: root.showGroundTrack
            geometry: MeshGeometry { objectName: "dropGeom" }
            materials: DefaultMaterial {
                lighting: DefaultMaterial.NoLighting
                diffuseColor: "#1b1b1b"
                opacity: 0.45
                lineWidth: 1
            }
        }

        // ---- rocket ------------------------------------------------------------------------
        Node {
            id: rocket
            position: root.rocketPos
            rotation: root.rocketRot
            scale: Qt.vector3d(root.rocketScale, root.rocketScale, root.rocketScale)

            Model {
                geometry: MeshGeometry { objectName: "bodyGeom" }
                materials: PrincipledMaterial { baseColor: "#f2f1ed"; roughness: 0.38; cullMode: Material.NoCulling }
            }
            Model {
                geometry: MeshGeometry { objectName: "noseGeom" }
                materials: PrincipledMaterial { baseColor: "#e0652b"; roughness: 0.35; cullMode: Material.NoCulling }
            }
            Model {
                geometry: MeshGeometry { objectName: "finGeom" }
                materials: PrincipledMaterial { baseColor: "#2c2d30"; roughness: 0.5; cullMode: Material.NoCulling }
            }
            Model {   // fin on the board's +x side, so roll is visible
                geometry: MeshGeometry { objectName: "fin1Geom" }
                materials: PrincipledMaterial { baseColor: "#d23c3c"; roughness: 0.5; cullMode: Material.NoCulling }
            }
            Model {
                visible: root.burning
                geometry: MeshGeometry { objectName: "flameGeom" }
                materials: PrincipledMaterial {
                    lighting: PrincipledMaterial.NoLighting
                    baseColor: "#ffc061"
                    opacity: 0.85
                    cullMode: Material.NoCulling
                }
            }
            PerspectiveCamera {
                id: boardCam
                position: root.boardCamPos
                rotation: root.boardCamRot
                fieldOfView: 80
                clipNear: 0.01
                clipFar: 80000
            }
        }

        // ---- cameras -----------------------------------------------------------------------
        Node {   // orbit rig: chase (around the rocket) or overview (around the whole flight)
            position: root.camMode === 1 ? root.overviewTarget : root.rocketCenter
            eulerRotation.y: root.camYaw
            Node {
                eulerRotation.x: -root.camPitch
                PerspectiveCamera {
                    id: orbitCam
                    z: root.orbitDist
                    fieldOfView: 50
                    clipNear: Math.max(0.02, root.orbitDist / 400)
                    clipFar: Math.max(80000, root.orbitDist * 30)
                }
            }
        }
        PerspectiveCamera {
            id: obsCam
            position: root.observerPos
            clipNear: 0.5
            clipFar: 80000
            fieldOfView: root.clamp((root.autoZoom
                ? 2 * Math.atan(root.rocketLength * root.rocketScale / 0.12 / 2 / root.obsDist) * 180 / Math.PI
                : 50) * root.obsZoom, 0.3, 100)
        }
    }

    function aimObserver() { obsCam.lookAt(root.rocketCenter) }
    onRocketCenterChanged: if (camMode === 2) aimObserver()
    onObserverPosChanged: aimObserver()
    onCamModeChanged: if (camMode === 2) aimObserver()

    // ---- mouse -----------------------------------------------------------------------------
    MouseArea {
        anchors.fill: parent
        acceptedButtons: Qt.LeftButton | Qt.RightButton | Qt.MiddleButton
        property real lx: 0
        property real ly: 0
        onPressed: (m) => { lx = m.x; ly = m.y }
        onPositionChanged: (m) => {
            if (root.camMode <= 1) {
                root.camYaw -= (m.x - lx) * 0.3
                root.camPitch = root.clamp(root.camPitch + (m.y - ly) * 0.3, -10, 89)
            }
            lx = m.x; ly = m.y
        }
        onWheel: (w) => {
            var f = Math.pow(1.0015, -w.angleDelta.y)
            if (root.camMode === 0) root.chaseDist = root.clamp(root.chaseDist * f, 0.2, 200000)
            else if (root.camMode === 1) root.overviewDist = root.clamp(root.overviewDist * f, 1, 2000000)
            else if (root.camMode === 2) root.obsZoom = root.clamp(root.obsZoom * f, 0.01, 30)
        }
        onDoubleClicked: root.resetCamera()
    }

    // ---- overlays ----------------------------------------------------------------------------
    Rectangle {
        x: 12; y: 12
        radius: 6
        color: "#b3101316"
        visible: root.hud !== ""
        width: hudText.implicitWidth + 22
        height: hudText.implicitHeight + 16
        Text {
            id: hudText
            x: 11; y: 8
            text: root.hud
            color: "#f0efec"
            textFormat: Text.RichText
            font.family: "Consolas"
            font.pixelSize: 13
        }
    }
    Item {   // north arrow (orbit cameras only)
        visible: root.camMode <= 1
        anchors.right: parent.right
        anchors.top: parent.top
        anchors.margins: 14
        width: 46; height: 46
        Rectangle { anchors.fill: parent; radius: 23; color: "#b3101316" }
        Item {
            anchors.fill: parent
            rotation: root.camYaw
            Text {
                anchors.horizontalCenter: parent.horizontalCenter
                y: 2
                text: "N"
                color: "#ff8a5c"
                font.bold: true
                font.pixelSize: 13
            }
            Rectangle { x: 22; y: 18; width: 2; height: 18; color: "#f0efec" }
        }
    }
    Rectangle {
        anchors.horizontalCenter: parent.horizontalCenter
        y: 14
        radius: 6
        color: "#cc101316"
        visible: root.notice !== ""
        width: noticeText.implicitWidth + 24
        height: noticeText.implicitHeight + 14
        Text { id: noticeText; anchors.centerIn: parent; text: root.notice; color: "#f0efec"; font.pixelSize: 13 }
    }
    Text {
        anchors.left: parent.left
        anchors.bottom: parent.bottom
        anchors.margins: 8
        color: "#e6ffffff"
        style: Text.Outline
        styleColor: "#80000000"
        font.pixelSize: 11
        text: root.camMode <= 1 ? "Drag: orbit   Wheel: zoom   Double-click: reset view"
            : root.camMode === 2 ? "Wheel: zoom   Double-click: reset zoom" : "Onboard camera, looking toward the tail"
    }
    Text {
        anchors.right: parent.right
        anchors.bottom: parent.bottom
        anchors.margins: 6
        visible: root.attribution !== ""
        text: root.attribution
        color: "#e6ffffff"
        style: Text.Outline
        styleColor: "#80000000"
        font.pixelSize: 10
    }
}
