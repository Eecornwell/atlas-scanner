import SwiftUI

struct ContentView: View {
    @EnvironmentObject var sessionManager: CaptureSessionManager
    @Environment(\.verticalSizeClass) private var verticalSizeClass
    @State private var showCalibration = false
    @State private var configuredCameraCount = 0

    var body: some View {
        NavigationStack {
            ZStack {
                if sessionManager.isSessionActive,
                   let session = sessionManager.arkitCapture.session {
                    ARCameraView(
                        session: session,
                        showMesh: sessionManager.showMesh,
                        coverage: sessionManager.coverage,
                        showCoverage: sessionManager.showCoverage,
                        guide: sessionManager.guide,
                        showGuide: sessionManager.showPanoramaGuide
                    )
                    .ignoresSafeArea()

                    CaptureOverlayView()
                } else {
                    homeView
                }
            }
            .navigationTitle(sessionManager.isSessionActive ? "" : "ATLAS Mobile Capture")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar(hidesNavigationBar ? .hidden : .visible, for: .navigationBar)
            .sheet(isPresented: $sessionManager.showExportSheet) {
                if let dir = sessionManager.sessionDirectory {
                    SessionExportView(sessionDirectory: dir)
                }
            }
            .sheet(isPresented: $showCalibration) {
                NavigationStack {
                    CalibrationView()
                }
            }
        }
    }

    /// The logo header at the top of the home screen. Portrait only: in
    /// landscape the home controls need the whole height, so the screen
    /// keeps the navigation bar title instead.
    private var showsLogoHeader: Bool {
        verticalSizeClass != .compact
    }

    /// Hidden during a session (camera view) and behind the logo header,
    /// which then shows the title itself.
    private var hidesNavigationBar: Bool {
        sessionManager.isSessionActive || showsLogoHeader
    }

    private var homeView: some View {
        VStack(spacing: 20) {
            // The square ATLAS logo (AtlasLogo in Assets.xcassets: the app
            // icon artwork with black and grey swapped), first on screen.
            if showsLogoHeader {
                VStack(spacing: 8) {
                    Image(decorative: "AtlasLogo")
                        .resizable()
                        .scaledToFit()
                        .frame(width: 120, height: 120)
                    Text("ATLAS Mobile Capture")
                        .font(.headline)
                }
            }

            SessionStatusView()

            if configuredCameraCount > 0 {
                Label(
                    "\(configuredCameraCount) Insta360 camera\(configuredCameraCount == 1 ? "" : "s") configured",
                    systemImage: "camera.fill"
                )
                .font(.subheadline)
                .foregroundColor(.green)
            } else {
                Label("No external cameras — iPhone only", systemImage: "iphone")
                    .font(.subheadline)
                    .foregroundColor(.secondary)
            }

            Spacer()

            CaptureControlsView()

            Spacer()

            // .visible: the home screen hides the navigation bar in portrait;
            // pushed screens need theirs for the title and back button.
            NavigationLink("Sessions") {
                SessionListView()
                    .toolbar(.visible, for: .navigationBar)
            }

            Button("Calibration") {
                Task {
                    await sessionManager.startSession()
                    showCalibration = true
                }
            }

            NavigationLink("Camera Settings") {
                CameraSettingsView()
                    .toolbar(.visible, for: .navigationBar)
            }
        }
        .padding()
        .onAppear {
            configuredCameraCount = MultiCameraConfig.loadFromDeviceOrBundle().cameras.count
        }
    }
}
