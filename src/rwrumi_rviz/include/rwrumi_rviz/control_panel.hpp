// RViz panel "RWRUMI control".
//
// Shows the parts of the teleop setup (from the supervisor's /umi/control/parts) with a status light
// and Start/Stop, Zero glove, the ORCA buttons and STOP ALL. Everything is a ROS service call; the
// panel itself keeps no state of the setup:
//   /umi/control/<part>/start|stop, /umi/control/stop_all            std_srvs/Trigger (rwrumi_viz supervisor)
//   /umi/glove/zero                                                  std_srvs/Trigger (glove node)
//   /umi/orca/enable                                                 std_srvs/SetBool (ORCA driver)
#pragma once

#include <QLabel>
#include <QPushButton>
#include <QTimer>

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

class QGridLayout;

namespace rwrumi_rviz
{

// What arrives from ROS (subscriptions and service answers), handed to the Qt timer.
struct Inbox
{
  std::mutex mutex;
  std::optional<diagnostic_msgs::msg::DiagnosticArray> parts;
  std::chrono::steady_clock::time_point parts_time;
  std::deque<std::pair<std::string, bool>> replies;   // text, success
};

class ControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit ControlPanel(QWidget * parent = nullptr);
  ~ControlPanel() override;
  void onInitialize() override;

private Q_SLOTS:
  void refresh();

private:
  struct Row
  {
    std::string key;
    QLabel * light;
    QLabel * title;
    QLabel * detail;
    QPushButton * button;
  };

  QPushButton * button(const QString & text, const QString & tip);
  void rebuild_rows(const diagnostic_msgs::msg::DiagnosticArray & parts);
  void call(const std::string & service, const std::string & what);
  void call_enable(bool on);
  void say(const QString & text, bool ok);

  // The panel's own node, spun from the Qt timer. Not RViz's node: RViz keeps weak references to
  // everything created on its node until RViz ends, after this plugin's library is unloaded.
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::shared_ptr<Inbox> inbox_ = std::make_shared<Inbox>();
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr parts_sub_;
  std::map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> triggers_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr enable_client_;

  QGridLayout * grid_;
  std::vector<Row> rows_;
  std::map<std::string, std::string> states_;   // part key -> running | stopping | stopped | failed
  QLabel * waiting_;
  QPushButton * zero_;
  QPushButton * enable_;
  QPushButton * disable_;
  QPushButton * stop_all_;
  QLabel * message_;
  QTimer * timer_;
};

}  // namespace rwrumi_rviz
