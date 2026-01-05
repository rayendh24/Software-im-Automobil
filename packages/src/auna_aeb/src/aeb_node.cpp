// ============================================================================
// 
//  "Automatic Emergency Braking" (AEB) Knoten Node
//
//          Diese Implementierung überwacht per LaserScan die Szene vor dem
//          Roboter und berechnet eine Time-To-Collision (TTC) entlang der
//          Vorwärtsrichtung. Unterschreitet die minimale TTC im Frontsektor
//          einen Schwellwert und bleibt dies über eine kurze Zeitspanne
//          bestehen (Hysterese via Tick-Counter), wird per Service-Call ein
//          Notstopp ausgelöst. Umgekehrt wird die Bremse erst dann wieder
//          gelöst, wenn die TTC ausreichend lange oberhalb eines (höheren)
//          Freigabe-Schwellenwertes liegt – ebenfalls mit Hysterese. Zusätzlich
//          verhindert der Knoten das Lösen der Bremse, solange der Fahrer/die
//          Teleop noch aktiv Vorwärtsfahrt kommandiert (forward command), und
//          erlaubt explizit das Lösen bei Rückwärtsbefehl (reverse intent).
//
// Wichtige Konzepte:
//   • TTC (Time-To-Collision): t = Distanz / (Geschwindigkeit entlang Beam)
//   • Sektorfilter: Nur Laserstrahlen innerhalb ±max_front_angle werden genutzt.
//   • Zeit-Hysterese (Ticks): vermeidet Flattern/Chatter durch Messrauschen.
//   • Fahrerintention: Rückwärtsbefehl hebt Bremse, aktiver Vorwärtsbefehl
//     hält sie – selbst wenn es „safe“ aussieht.
//
// Annahmen/Limitierungen:
//   • Es wird nur die x-Linear-Geschwindigkeit in Roboterkoordinaten genutzt.
//   • LaserScan-Geometrie plausibel kalibriert; ranges liefern valide Werte.
//   • Service /trigger_emergency_stop existiert (std_srvs/SetBool).
//   • Timer läuft in 1-ms-Schritten; ein Tick = 1 ms.
//
// Tuning-Stellschrauben (Parameter + Konstanten):
//   • ttc_threshold_brake    – ab welcher TTC „Gefahr“ gezählt wird
//   • ttc_threshold_release  – ab welcher TTC „Sicherheit“ gezählt wird
//   • danger_count_threshold_ – wie viele „Gefahr“-Ticks bis zur Bremsung
//   • safe_count_threshold_   – wie viele „Sicher“-Ticks bis zur Freigabe
//   • max_front_angle        – Breite des Frontsektors (Field-of-View)
//   • min_speed              – Geschwindigkeitsschwelle; darunter keine TTC
// ============================================================================

#include <chrono>
#include <cmath>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_srvs/srv/set_bool.hpp"

using namespace std::chrono_literals; // erlaubt Literale wie 1ms für std::chrono

class AebNode : public rclcpp::Node
{
public:
  AebNode()
  : Node("aeb_node"),
    have_scan_(false),     // Marker: ob bereits ein LaserScan empfangen wurde
    have_odom_(false),     // Marker: ob bereits Odometrie empfangen wurde
    have_cmd_(false),      // Marker: ob bereits Teleop-Kommandos empfangen wurden
    current_velocity_(0.0),// aktuelle Vorwärtsgeschwindigkeit aus Odometrie [m/s]
    last_cmd_vel_x_(0.0),  // letzte vom Fahrer/Teleop gewünschte x-Geschwindigkeit [m/s]
    braking_active_(false),// Zustand der Notbremse (true = aktiv)
    danger_count_(0),      // kumulierte aufeinanderfolgende „Gefahr“-Ticks
    safe_count_(0)         // kumulierte aufeinanderfolgende „Sicher“-Ticks
  {
    // -----------------------------
    // Parameterdeklaration + Lesen (configurable via launch file)
    // -----------------------------
    // ttc_threshold_brake:
    //   Wird die minimal beobachtete TTC kleiner als dieser Wert, gilt die
    //   Situation als „gefährlich“ und der Gefahrzähler wird erhöht
    this->declare_parameter<double>("ttc_threshold_brake", 0.35);   // brake when TTC < 0.35 s

    // ttc_threshold_release:
    //   Wird die minimal beobachtete TTC größer als dieser Wert, gilt die
    //   Situation als „sicher“ und der Sicherzähler wird erhöht
    this->declare_parameter<double>("ttc_threshold_release", 0.90); // release when TTC > 0.90 s

    // max_front_angle:
    //   Winkelhalbweite des Frontsektors (in Radiant), innerhalb dessen
    //   Laserstrahlen für die TTC-Berechnung berücksichtigt werden
    this->declare_parameter<double>("max_front_angle", 0.20);       // ~ 11.5°

    // min_speed:
    //   Unterhalb dieser Vorwärtsgeschwindigkeit wird keine TTC berechnet
    //   (Vermeidung von Divisionen nahe 0 und instabilem Verhalten)
    this->declare_parameter<double>("min_speed", 0.05);             // ignore TTC below 5 cm/s

    // Parameterwerte aus dem Parameter-Server übernehmen
    this->get_parameter("ttc_threshold_brake", ttc_threshold_brake_);
    this->get_parameter("ttc_threshold_release", ttc_threshold_release_);
    this->get_parameter("max_front_angle", max_front_angle_);
    this->get_parameter("min_speed", min_speed_);

    // -----------------------------
    // Subscribers
    // -----------------------------
    // LaserScan – primärer Sensor zur Distanzmessung vor dem Roboter
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/robot1/scan", 10, // QoS-Tiefe 10 (FIFO)
      std::bind(&AebNode::scanCallback, this, std::placeholders::_1));

    // Odometrie – liefert lineare x-Geschwindigkeit in Roboterbasis
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/robot1/odom", 10,
      std::bind(&AebNode::odomCallback, this, std::placeholders::_1));

    // Teleop (Fahrerintention) – Twist mit Zeitstempel
    // Sonderfälle:
    //   • Rückwärtsbefehl: Bremse sofort lösen (wenn aktiv)
    //   • Vorwärtsbefehl: Freigabe blockieren (Brake stays ON)
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/robot1/cmd_vel/teleop", 10,
      std::bind(&AebNode::cmdVelCallback, this, std::placeholders::_1));

    // -----------------------------
    // Notstopp-Service-Client Service Client
    // -----------------------------
    // Erwartet std_srvs/SetBool:
    //   data=true  -> Bremse aktivieren
    //   data=false -> Bremse lösen
    emergency_client_ = this->create_client<std_srvs::srv::SetBool>(
      "/trigger_emergency_stop");

    // -----------------------------
    // Zyklischer Timer (main loop)
    // -----------------------------
    // Periodische Auswertung:
    //   • Schrittweite: 1 ms (high-rate callback)
    //   • State-Machine (Gefahr/Sicher-Ticks, Hysterese) läuft hier.
    timer_ = this->create_wall_timer(
      1ms, std::bind(&AebNode::timerCallback, this));

    // Startup-Log mit den aktuell verwendeten Parametern
    RCLCPP_INFO(this->get_logger(),
      "AEB node started (ttc_brake=%.2f, ttc_release=%.2f, max_front_angle=%.2f rad, min_speed=%.2f m/s)",
      ttc_threshold_brake_, ttc_threshold_release_,
      max_front_angle_, min_speed_);
  }

private:
  // -----------------------------
  // Internal statee / Parameter 
  // -----------------------------
  sensor_msgs::msg::LaserScan::SharedPtr last_scan_; // letzter empfangener Scan
  bool have_scan_;    // true sobald erster Scan empfangen wurde
  bool have_odom_;    // true sobald erste Odometrie empfangen wurde
  bool have_cmd_;     // true sobald erster Teleop-Befehl empfangen wurde

  double current_velocity_;   // Vorwärtsgeschwindigkeit aus Odometrie [m/s]
  double last_cmd_vel_x_;     // letzte x-Vel aus Teleop [m/s]

  double ttc_threshold_brake_;   // TTC-Schwelle für „danger“
  double ttc_threshold_release_; // TTC-Schwelle für „safe“
  double max_front_angle_;       // Halbwinkel des Frontsektors [rad]
  double min_speed_;             // Mindestgeschwindigkeit für TTC-Bewertung

  bool braking_active_;          // Status der Notbremse (brake active)

  int danger_count_;             // Zähler für konsekutive „Gefahr“-Ticks
  int safe_count_;               // Zähler für konsekutive „Sicher“-Ticks

  // Hysterese-Konstanten in Timer-Ticks (1 Tick = 1 ms)
  // Höhere danger_count_threshold_: spätere Bremsung (delayed trigger)
  // Höhere safe_count_threshold_: spätere Freigabe (delayed release)
  const int danger_count_threshold_ = 30;  // 30 ms of danger before braking
  const int safe_count_threshold_   = 80;  // 80 ms of safe before releasing

  // -----------------------------
  // ROS Handles
  // -----------------------------
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr emergency_client_;
  rclcpp::TimerBase::SharedPtr timer_;

  // --------------------------------------------------------------------------
  // Callback: LaserScan – speichert die letzte Messung und setzt have_scan_
  // --------------------------------------------------------------------------
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    last_scan_ = msg;   // komplette Nachricht zwischenspeichern
    have_scan_ = true;  // ab jetzt kann ausgewertet werden (sofern Odom vorhanden)
  }

  // --------------------------------------------------------------------------
  // Callback: Odometrie – aktualisiert die aktuelle Vorwärtsgeschwindigkeit
  // --------------------------------------------------------------------------
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // Hinweis: Es wird nur die x-Komponente in der Roboter-Basis genutzt.
    // Falls das Odom-Frame anders orientiert ist, Vorzeichen/Rotation checken.
    current_velocity_ = msg->twist.twist.linear.x;
    have_odom_ = true;
  }

  // --------------------------------------------------------------------------
  // Callback: Teleop ,speichert letzte Fahrerintention (x-Geschwindigkeit)
  // --------------------------------------------------------------------------
  void cmdVelCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg)
  {
    last_cmd_vel_x_ = msg->twist.linear.x;
    have_cmd_ = true;
  }

  // --------------------------------------------------------------------------
  // Timer-Callback – Herzstück der Zustandslogik (state machine)
  //
  // Reihenfolge:
  //   1) Prüfen, ob Scan & Odom da sind.
  //   2) Sonderfall: Reverse-Command → Bremse ggf. lösen, Counter reset.
  //   3) Bei sehr kleiner Speed: keine TTC-Bewertung (early exit).
  //   4) TTC-Berechnung im Frontsektor → min_ttc bestimmen.
  //   5) Hysteresezähler (danger/safe) anhand min_ttc updaten.
  //   6) Zustandswechsel: Bremse setzen/lösen nach Zählern + Fahrerintention.
  // --------------------------------------------------------------------------
  void timerCallback()
  {
    // Ohne gültigen Scan oder Odometrie keine sinnvolle Entscheidung möglich
    if (!have_scan_ || !have_odom_) {
      return;
    }

    // (1) Fahrerintention „Rückwärts“: sofortiges Lösen der Bremse, selbst wenn
    //     Odometrie 0 meldet (typischer Fall bei aktivem E-Stop).
    if (have_cmd_ && last_cmd_vel_x_ < -0.1) {
      if (braking_active_) {
        RCLCPP_INFO(this->get_logger(),
                    "Reverse command (cmd=%.2f m/s) -> RELEASE EMERGENCY STOP",
                    last_cmd_vel_x_);
        sendEmergencyStop(false); // Service: Bremse lösen
        braking_active_ = false;
      }
      // In jedem Fall Zähler zurücksetzen, um Artefakte zu vermeiden
      danger_count_ = 0;
      safe_count_ = 0;
      return; // keine weitere Bewertung in diesem Tick notwendig
    }

    // (2) Bei sehr kleiner Vorwärtsgeschwindigkeit erfolgt keine TTC-Bewertung.
    //     Begründung: TTC = r / v_beam wäre numerisch instabil und praktisch
    //     wenig aussagekräftig, wenn der Roboter quasi steht.
    if (std::abs(current_velocity_) < min_speed_) {
      return;
    }

    // (3) Bestimme die minimale TTC im Frontsektor
    const auto & scan = *last_scan_;
    double min_ttc = std::numeric_limits<double>::infinity(); // Startwert „kein Risiko“

    const size_t n = scan.ranges.size();
    for (size_t i = 0; i < n; ++i) {
      double r = scan.ranges[i]; // gemessene Entfernung des i-ten Beams

      // Ungültige Messungen überspringen:
      //  • not infinite
      //  • außerhalb des spezifizierten Messbereichs
      if (!std::isfinite(r) || r <= scan.range_min || r >= scan.range_max) {
        continue;
      }

      // Winkel dieses Strahls relativ zur Roboter-x-Achse
      double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;

      // Nur Strahlen im Frontsektor berücksichtigen (symmetrisch um 0)
      if (std::abs(angle) > max_front_angle_) {
        continue;
      }

      // Projektion der Vorwärtsgeschwindigkeit auf die Strahlrichtung:
      //   v_beam = v * cos(angle)
      // Relevanz nur bei v_beam > 0 (wir fahren auf das Objekt zu).
      double v_beam = current_velocity_ * std::cos(angle);

      if (v_beam <= 0.0) {
        continue; // wegdrehen/seitwärts – keine Frontkollision
      }

      // TTC dieses Strahls: Zeit bis zum Kontakt entlang des Beams
      double ttc = r / v_beam;
      if (ttc < min_ttc) {
        min_ttc = ttc; // globales Minimum aktualisieren
      }
    }

    // (4) Update der Hysteresezähler auf Basis von min_ttc
    if (!std::isfinite(min_ttc)) {
      // Kein relevanter Beam gefunden -> als „tendenziell safe“ zählen
      danger_count_ = 0;
      safe_count_++;
    } else if (min_ttc < ttc_threshold_brake_) {
      // Unterhalb Gefahr-Schwelle -> danger counter++
      danger_count_++;
      safe_count_ = 0;
    } else if (min_ttc > ttc_threshold_release_) {
      // Oberhalb Freigabe-Schwelle -> safe counter++
      safe_count_++;
      danger_count_ = 0;
    } else {
      // Zwischen den Schwellen -> Graubereich → beide resetten
      danger_count_ = 0;
      safe_count_ = 0;
    }

    // (5) Anwendung der Hysterese und Zustandswechsel
    if (!braking_active_) {
      // Bremse aktuell nicht aktiv: prüfen, ob Gefahr stabil genug anliegt
      if (danger_count_ >= danger_count_threshold_) {
        RCLCPP_WARN(this->get_logger(),
                    "Sustained low TTC (%.3f s) for %d ticks -> TRIGGER EMERGENCY STOP",
                    min_ttc, danger_count_);
        sendEmergencyStop(true); // Service: Bremse aktivieren
        braking_active_ = true;
        danger_count_ = 0; // Zähler nach Zustandswechsel zurücksetzen
        safe_count_ = 0;
      }
    } else {
        // Bremse ist aktiv
        // Sicherheitsbedingung: Solange der Fahrer aktiv vorwärts kommandiert,
        // wird die Bremse NICHT gelöst – unabhängig vom TTC (safety first).
       bool forward_cmd = have_cmd_ && (last_cmd_vel_x_ > 0.1);
        if (forward_cmd) {
         // Kein Freigabezuwachs in diesem State
         safe_count_ = 0;
         return; // Bremse bleibt aktiv
        }

        // Nur ohne aktiven Vorwärtsbefehl darf eine Freigabe erwogen werden
        if (safe_count_ >= safe_count_threshold_) {
          RCLCPP_INFO(this->get_logger(),
                "Sustained safe TTC (%.3f s) for %d ticks -> RELEASE EMERGENCY STOP",
                min_ttc, safe_count_);
          sendEmergencyStop(false); // Service: Bremse lösen
          braking_active_ = false;
          danger_count_ = 0;
          safe_count_ = 0;
        }
    }
  }

  // --------------------------------------------------------------------------
  // Service-Aufruf an /trigger_emergency_stop (std_srvs/SetBool)
  //
  //   enable=true  -> Bremse setzen
  //   enable=false -> Bremse lösen
  //
  // Wartezeit auf Service-Verfügbarkeit ist kurz (100 ms). Falls der Service
  // nicht erreichbar ist, wird ein WARN geloggt und der Aufruf abgebrochen –
  // der interne Zustand bleibt konsistent (fire-and-forget Pattern unten).
  // --------------------------------------------------------------------------
  void sendEmergencyStop(bool enable)
  {
    if (!emergency_client_->wait_for_service(100ms)) {
      RCLCPP_WARN(this->get_logger(),
                  "Emergency stop service /trigger_emergency_stop not available");
      return;
    }

    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = enable; // gewünschter Zustand

    auto future = emergency_client_->async_send_request(request);
    (void)future; // Ergebnis wird bewusst nicht abgewartet (fire-and-forget)
  }
};

int main(int argc, char ** argv)
{
  // ROS 2 Initialisierung (init)
  rclcpp::init(argc, argv);

  // Node erzeugen und Event-Loop starten (spin)
  rclcpp::spin(std::make_shared<AebNode>());

  // Geordneter Shutdown von ROS 2
  rclcpp::shutdown();
  return 0;
}





