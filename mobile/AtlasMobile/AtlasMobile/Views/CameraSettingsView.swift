import SwiftUI

struct CameraSettingsView: View {
    @State private var config = MultiCameraConfig.loadFromDeviceOrBundle()
    /// Longest iPhone exposure: a denominator of
    /// IPhoneExposureLimit.choices, 0 for auto.
    @AppStorage(IPhoneExposureLimit.key) private var iphoneMaxExposure = 0
    @State private var showAddCamera = false
    @State private var editingIndex: Int?
    @State private var saveMessage: String?
    @State private var connectionStatus: String?
    @State private var isTesting = false
    @State private var connectionLog: [String] = []

    var body: some View {
        List {
            Section("Configured Cameras") {
                if config.cameras.isEmpty {
                    Text("No Insta360 cameras configured")
                        .foregroundColor(.secondary)
                } else {
                    ForEach(Array(config.cameras.enumerated()), id: \.offset) { index, cam in
                        HStack {
                            Toggle("", isOn: Binding(
                                get: { config.cameras[index].enabled },
                                set: { newVal in
                                    var cameras = config.cameras
                                    cameras[index].enabled = newVal
                                    config = MultiCameraConfig(
                                        cameras: cameras,
                                        iphone: config.iphone
                                    )
                                    save()
                                }
                            ))
                            .labelsHidden()
                            .fixedSize()
                            CameraRow(camera: cam)
                                .contentShape(Rectangle())
                                .onTapGesture { editingIndex = index }
                                .opacity(cam.enabled ? 1.0 : 0.4)
                        }
                    }
                    .onDelete(perform: deleteCamera)
                }
            }

            Section {
                Button {
                    showAddCamera = true
                } label: {
                    Label("Add Insta360 Camera", systemImage: "plus.circle")
                }
            }

            Section {
                Picker("Longest exposure", selection: $iphoneMaxExposure) {
                    ForEach(IPhoneExposureLimit.choices, id: \.self) { d in
                        Text(d == 0 ? "Auto" : "1/\(d) s").tag(d)
                    }
                }
            } header: {
                Text("iPhone Camera")
            } footer: {
                Text(Self.exposureNote)
            }

            if !config.cameras.isEmpty {
                Section("Connection Test") {
                    Button {
                        Task { await testConnection() }
                    } label: {
                        if isTesting {
                            HStack {
                                ProgressView()
                                    .padding(.trailing, 4)
                                Text("Connecting…")
                            }
                        } else {
                            Label("Test Connection", systemImage: "antenna.radiowaves.left.and.right")
                        }
                    }
                    .disabled(isTesting)

                    if let status = connectionStatus {
                        Text(status)
                            .font(.subheadline)
                            .foregroundColor(status.contains("connected") ? .green : .red)
                    }

                    if !connectionLog.isEmpty {
                        DisclosureGroup("Connection Log") {
                            ForEach(
                                Array(connectionLog.enumerated()),
                                id: \.offset
                            ) { _, line in
                                Text(line)
                                    .font(.system(.caption2, design: .monospaced))
                                    .foregroundColor(.secondary)
                            }
                        }
                        Button {
                            UIPasteboard.general.string = connectionLog
                                .joined(separator: "\n")
                        } label: {
                            Label("Copy Log to Clipboard", systemImage: "doc.on.doc")
                        }
                    }
                }
            }

            if let msg = saveMessage {
                Section {
                    Label(msg, systemImage: "checkmark.circle.fill")
                        .foregroundColor(.green)
                }
            }
        }
        .navigationTitle("Camera Settings")
        .sheet(isPresented: $showAddCamera) {
            CameraFormView(
                title: "Add Camera",
                buttonLabel: "Add",
                defaultId: nextCameraId()
            ) { newCamera in
                var cameras = config.cameras
                cameras.append(newCamera)
                config = MultiCameraConfig(
                    cameras: cameras,
                    iphone: config.iphone
                )
                save()
            }
        }
        .sheet(item: $editingIndex) { index in
            let cam = config.cameras[index]
            CameraFormView(
                title: "Edit Camera",
                buttonLabel: "Save",
                existing: cam
            ) { updated in
                var cameras = config.cameras
                cameras[index] = updated
                config = MultiCameraConfig(cameras: cameras, iphone: config.iphone)
                save()
            }
        }
    }

    private static let exposureNote =
        "A shorter exposure blurs less when you move, but the image is"
        + " noisier in dim rooms. Auto lets ARKit expose up to 1/60 s."
        + " Applies from the next session."

    private func deleteCamera(at offsets: IndexSet) {
        var cameras = config.cameras
        cameras.remove(atOffsets: offsets)
        config = MultiCameraConfig(cameras: cameras, iphone: config.iphone)
        save()
    }

    private func testConnection() async {
        isTesting = true
        connectionLog = []
        connectionStatus = "Searching (10s timeout)…"
        let manager = Insta360CaptureManager(config: config)
        manager.onLogMessage = { msg in
            Task { @MainActor in
                self.connectionLog.append(msg)
            }
        }
        await manager.discoverAndConnect()
        let count = manager.connectedCameras.count
        let total = config.cameras
            .filter(\.enabled).count
        if count == total {
            connectionStatus = "\(count) camera\(count == 1 ? "" : "s") connected"
        } else if count > 0 {
            connectionStatus = "\(count)/\(total) cameras connected"
        } else {
            connectionStatus = "No cameras found.\n"
                + "1. Power on the Insta360\n"
                + "2. Connect iPhone to camera WiFi\n"
                + "3. Verify serial number matches"
        }
        await manager.disconnect()
        isTesting = false
    }

    private func nextCameraId() -> String {
        let existing = Set(config.cameras.map(\.id))
        for n in 1...99 {
            let candidate = String(
                format: "insta360_%02d", n
            )
            if !existing.contains(candidate) {
                return candidate
            }
        }
        return "insta360_\(config.cameras.count + 1)"
    }

    private func save() {
        do {
            try config.saveToDocuments()
            saveMessage = "Saved — restart session to apply"
        } catch {
            saveMessage = nil
        }
    }
}

extension Int: @retroactive Identifiable {
    public var id: Int { self }
}

private struct CameraRow: View {
    let camera: CameraConfig

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack {
                Text(camera.id)
                    .font(.headline)
                Spacer()
                Image(systemName: "chevron.right")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            Text("\(camera.model) — \(camera.serial)")
                .font(.caption)
                .foregroundColor(.secondary)
            let e = camera.extrinsic
            Text("XYZ: \(e.x, specifier: "%.3f"), \(e.y, specifier: "%.3f"), \(e.z, specifier: "%.3f") m")
                .font(.system(.caption2, design: .monospaced))
                .foregroundColor(.secondary)
            Text("RPY: \(e.roll, specifier: "%.1f")° \(e.pitch, specifier: "%.1f")° \(e.yaw, specifier: "%.1f")°")
                .font(.system(.caption2, design: .monospaced))
                .foregroundColor(.secondary)
        }
        .padding(.vertical, 2)
    }
}

private struct CameraFormView: View {
    @Environment(\.dismiss) var dismiss

    let title: String
    let buttonLabel: String
    var onSave: (CameraConfig) -> Void

    @State private var id: String
    @State private var model: String
    @State private var serial: String
    @State private var forwardM: Double
    @State private var leftM: Double
    @State private var upM: Double
    @State private var rollDeg: Double
    @State private var pitchDeg: Double
    @State private var yawDeg: Double
    @State private var useMetric = true

    /// The saved entry being edited; nil when adding a camera.
    private let existing: CameraConfig?
    /// Its rig calibration results (RigCalibrationHistory).
    @State private var history: RigCalibrationHistory.Estimate?
    @State private var historyKey: String?
    @State private var historyNote: String?
    @State private var confirmUpdate = false
    @State private var confirmClear = false

    private let inchesToM = 0.0254

    init(title: String, buttonLabel: String,
         existing: CameraConfig? = nil,
         defaultId: String = "insta360_01",
         onSave: @escaping (CameraConfig) -> Void) {
        self.title = title
        self.buttonLabel = buttonLabel
        self.onSave = onSave
        self.existing = existing
        _id = State(initialValue: existing?.id ?? defaultId)
        _model = State(initialValue: existing?.model ?? "X5")
        _serial = State(initialValue: existing?.serial ?? "")
        _forwardM = State(initialValue: existing?.extrinsic.x ?? 0.0)
        _leftM = State(initialValue: existing?.extrinsic.y ?? 0.0)
        _upM = State(initialValue: existing?.extrinsic.z ?? 0.0)
        _rollDeg = State(initialValue: existing?.extrinsic.roll ?? 0.0)
        _pitchDeg = State(initialValue: existing?.extrinsic.pitch ?? 0.0)
        _yawDeg = State(initialValue: existing?.extrinsic.yaw ?? 0.0)
    }

    private func unitBinding(_ source: Binding<Double>) -> Binding<Double> {
        Binding(
            get: { useMetric ? source.wrappedValue : source.wrappedValue / inchesToM },
            set: { source.wrappedValue = useMetric ? $0 : $0 * inchesToM }
        )
    }

    private var unitLabel: String { useMetric ? "meters" : "inches" }

    private static let coordNote =
        "iPhone \u{2192} Insta360 offset. "
        + "Hold phone upright with "
        + "screen facing you:\n"
        + "\u{2022} Forward = away from you "
        + "(camera direction)\n"
        + "\u{2022} Left = your left\n"
        + "\u{2022} Up = toward sky\n"
        + "Right-hand Z-up, rotations "
        + "in ZYX order."

    private var referenceNote: some View {
        Section("Coordinate Reference") {
            Text(Self.coordNote)
                .font(.caption2)
                .foregroundColor(.secondary)
        }
    }

    private var positionSection: some View {
        Section("Mount Position (\(unitLabel))") {
            Picker("Units", selection: $useMetric) {
                Text("Metric (m)").tag(true)
                Text("Imperial (in)").tag(false)
            }
            .pickerStyle(.segmented)
            NumberField(
                "Forward / X (\(unitLabel))",
                value: unitBinding($forwardM)
            )
            NumberField(
                "Left / Y (\(unitLabel))",
                value: unitBinding($leftM)
            )
            NumberField(
                "Up / Z (\(unitLabel))",
                value: unitBinding($upM)
            )
        }
    }

    private var rotationSection: some View {
        Section("Mount Rotation (degrees)") {
            NumberField(
                "Roll (\u{00B0} about X)",
                value: $rollDeg
            )
            NumberField(
                "Pitch (\u{00B0} about Y)",
                value: $pitchDeg
            )
            NumberField(
                "Yaw (\u{00B0} about Z)",
                value: $yawDeg
            )
        }
    }

    // MARK: - Calibration history

    private static let noHistoryNote =
        "No results yet. Each session exported with \u{201C}Calibrate rig"
        + " before export\u{201D} on and calibrated is saved here."

    private static let clearNote =
        "Removes this camera's stored results. Do this after remounting"
        + " the 360 camera."

    private static var heldAsideNote: String {
        String(format: "The newest result is more than %.1f° from the"
            + " average and is left out until another session agrees"
            + " with it.", RigCalibrationHistory.resetDeg)
    }

    /// The values in the fields, as Camera Settings stores them.
    private var fieldValues: RigidTransform {
        RigidTransform(
            roll: rollDeg, pitch: pitchDeg, yaw: yawDeg,
            x: forwardM, y: leftM, z: upM)
    }

    private var historySection: some View {
        Section {
            if let h = history {
                Text(historySummary(h))
                    .font(.caption)
                Text(historyDifference(h))
                    .font(.caption)
                if h.heldAside > 0 {
                    Text(Self.heldAsideNote)
                        .font(.caption2)
                        .foregroundColor(.orange)
                }
                Button {
                    confirmUpdate = true
                } label: {
                    Label("Update Mount Position", systemImage: "scope")
                }
                .alert("Update Mount Position?",
                       isPresented: $confirmUpdate) {
                    if h.centre != nil {
                        Button("Rotation and Position") {
                            fillFromHistory(withCentre: true)
                        }
                    }
                    Button("Rotation Only") {
                        fillFromHistory(withCentre: false)
                    }
                    Button("Cancel", role: .cancel) {}
                } message: {
                    Text(updateMessage(h))
                }
                Button(role: .destructive) {
                    confirmClear = true
                } label: {
                    Label("Clear History", systemImage: "trash")
                }
                .alert("Clear Calibration History?",
                       isPresented: $confirmClear) {
                    Button("Clear", role: .destructive) { clearHistory() }
                    Button("Cancel", role: .cancel) {}
                } message: {
                    Text(Self.clearNote)
                }
            } else {
                Text(Self.noHistoryNote)
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            if let note = historyNote {
                Text(note)
                    .font(.caption)
                    .foregroundColor(.green)
            }
        } header: {
            Text("Calibration History")
        }
    }

    private func resultCount(_ n: Int) -> String {
        n == 1 ? "1 result" : "\(n) results"
    }

    private func historySummary(
        _ h: RigCalibrationHistory.Estimate
    ) -> String {
        var s = resultCount(h.used.count) + " averaged, "
        s += RigCalibrationHistory.dayRange(h.first, h.last)
        if h.stored > h.used.count { s += " (\(h.stored) stored)" }
        s += String(format: "; spread %.2f°", h.spreadDeg)
        if h.centreCount > 0 {
            s += "; centre from " + resultCount(h.centreCount)
        } else {
            s += "; no centre measured"
        }
        return s
    }

    private func historyDifference(
        _ h: RigCalibrationHistory.Estimate
    ) -> String {
        let d = h.difference(from: fieldValues)
        var s = String(format: "Average vs the values above: %.2f°", d.deg)
        if let cm = d.cm { s += String(format: ", centre %.1f cm", cm) }
        return s
    }

    private func updateMessage(
        _ h: RigCalibrationHistory.Estimate
    ) -> String {
        let d = h.difference(from: fieldValues)
        var s = "Fills the fields above with the average of "
        s += resultCount(h.used.count)
        s += String(format: " (%.2f° from the current values", d.deg)
        if let cm = d.cm { s += String(format: ", centre %.1f cm", cm) }
        s += "). Rotation Only keeps the 360 camera's centre where it is,"
        s += " so the position fields can change slightly too."
        s += " Tap Save to keep the new values."
        return s
    }

    private func fillFromHistory(withCentre: Bool) {
        guard let h = history else { return }
        let v = h.mountPosition(
            keeping: fieldValues, withCentre: withCentre)
        forwardM = v.x
        leftM = v.y
        upM = v.z
        rollDeg = v.roll
        pitchDeg = v.pitch
        yawDeg = v.yaw
        historyNote = "Filled from the average. Tap Save to keep"
            + " these values."
    }

    private func clearHistory() {
        guard let key = historyKey else { return }
        RigCalibrationHistory.clear(cameraKey: key)
        reloadHistory()
        historyNote = "History cleared."
    }

    private func reloadHistory() {
        guard let cam = existing else { return }
        let entries = RigCalibrationHistory.load()
        let key = RigCalibrationHistory.cameraKey(
            forSettings: cam, in: entries)
        historyKey = key
        if let key {
            history = RigCalibrationHistory.estimate(
                entries.filter { $0.cameraKey == key })
        } else {
            history = nil
        }
    }

    var body: some View {
        NavigationStack {
            Form {
                Section("Camera Info") {
                    TextField("ID (e.g. insta360_01)", text: $id)
                    TextField("Model (e.g. X5)", text: $model)
                    TextField("Serial Number", text: $serial)
                }
                referenceNote
                positionSection
                rotationSection
                if existing != nil {
                    historySection
                }
            }
            .onAppear { reloadHistory() }
            .navigationTitle(title)
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button(buttonLabel) {
                        let cam = CameraConfig(
                            id: id,
                            model: model,
                            serial: serial,
                            extrinsic: RigidTransform(
                                roll: rollDeg, pitch: pitchDeg, yaw: yawDeg,
                                x: forwardM, y: leftM, z: upM
                            ),
                            // Kept from the saved entry: Save used to
                            // drop its mask and switch it back on.
                            mask: existing?.mask,
                            faceCount: existing?.faceCount ?? 8,
                            tileFov: existing?.tileFov ?? 65.0,
                            enabled: existing?.enabled ?? true
                        )
                        onSave(cam)
                        dismiss()
                    }
                    .disabled(id.isEmpty)
                }
            }
        }
    }
}

private struct NumberField: View {
    let label: String
    @Binding var value: Double

    init(_ label: String, value: Binding<Double>) {
        self.label = label
        self._value = value
    }

    var body: some View {
        HStack {
            Text(label)
            Spacer()
            Button {
                value = -value
            } label: {
                Image(systemName: "plus.forwardslash.minus")
                    .font(.caption)
                    .foregroundColor(.accentColor)
            }
            .buttonStyle(.bordered)
            .controlSize(.small)
            TextField("0.0", value: $value, format: .number)
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 100)
        }
    }
}
