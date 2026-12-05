import Foundation

/// Which control plane the app talks to: AWS (cloud, the unchanged default)
/// or a local Ground Control Station (see docs/control-plane.md in the eco repo) - a PC, Mac, or
/// NVIDIA Thor on the same network running its own models instead of Bedrock.
enum ControlPlane: String, Codable {
    case cloud
    case gcs
}

/// Runtime-configurable GCS connection settings, persisted across launches
/// (host/port in UserDefaults, the pairing token in the Keychain via the
/// existing KeychainHelper - see AuthService.swift). Cloud mode is
/// unaffected: it keeps using the compiled AWSConfig constants exactly as
/// before. Edited from Views/Settings/ControlPlaneSettingsView.swift.
@Observable
final class GCSSettings {
    static let shared = GCSSettings()

    private enum Keys {
        static let controlPlane = "gcs.controlPlane"
        static let host = "gcs.host"
        static let httpPort = "gcs.httpPort"
        static let mqttPort = "gcs.mqttPort"
        static let videoPort = "gcs.videoPort"
        static let pairingTokenKeychainKey = "gcs.pairingToken"
    }

    var controlPlane: ControlPlane {
        didSet { UserDefaults.standard.set(controlPlane.rawValue, forKey: Keys.controlPlane) }
    }
    var host: String {
        didSet { UserDefaults.standard.set(host, forKey: Keys.host) }
    }
    /// The GCS's HTTP API port (the GCS's http.port setting, default 8080).
    var httpPort: Int {
        didSet { UserDefaults.standard.set(httpPort, forKey: Keys.httpPort) }
    }
    /// The GCS's mosquitto broker port (the GCS's mqtt.port setting, default 1883).
    var mqttPort: Int {
        didSet { UserDefaults.standard.set(mqttPort, forKey: Keys.mqttPort) }
    }
    /// The live-video MJPEG bridge port (drone/sim/video_bridge.py, default 8091).
    /// Only used in GCS mode; cloud mode streams via KVS WebRTC instead.
    var videoPort: Int {
        didSet { UserDefaults.standard.set(videoPort, forKey: Keys.videoPort) }
    }
    var pairingToken: String {
        didSet {
            if let data = pairingToken.data(using: .utf8) {
                KeychainHelper.save(data, forKey: Keys.pairingTokenKeychainKey)
            }
        }
    }

    var isGCSMode: Bool { controlPlane == .gcs }

    /// The HTTP API base URL for the active control plane - AWSConfig's
    /// compiled endpoint for cloud, or this box's own host:httpPort for GCS.
    var baseURLString: String {
        switch controlPlane {
        case .cloud:
            return AWSConfig.apiEndpoint
        case .gcs:
            return "http://\(host):\(httpPort)"
        }
    }

    /// Base URL of the local MJPEG video bridge (GCS mode only). Returns nil in
    /// cloud mode, where live video comes from KVS WebRTC per-drone instead.
    var videoBaseURLString: String? {
        guard controlPlane == .gcs else { return nil }
        return "http://\(host):\(videoPort)"
    }

    private init() {
        let storedPlane = UserDefaults.standard.string(forKey: Keys.controlPlane)
            .flatMap(ControlPlane.init(rawValue:))
        self.controlPlane = storedPlane ?? .cloud
        self.host = UserDefaults.standard.string(forKey: Keys.host) ?? ""
        let storedHTTPPort = UserDefaults.standard.integer(forKey: Keys.httpPort)
        self.httpPort = storedHTTPPort == 0 ? 8080 : storedHTTPPort
        let storedMQTTPort = UserDefaults.standard.integer(forKey: Keys.mqttPort)
        self.mqttPort = storedMQTTPort == 0 ? 1883 : storedMQTTPort
        let storedVideoPort = UserDefaults.standard.integer(forKey: Keys.videoPort)
        self.videoPort = storedVideoPort == 0 ? 8091 : storedVideoPort
        if let data = KeychainHelper.load(forKey: Keys.pairingTokenKeychainKey),
           let token = String(data: data, encoding: .utf8) {
            self.pairingToken = token
        } else {
            self.pairingToken = ""
        }
    }
}
