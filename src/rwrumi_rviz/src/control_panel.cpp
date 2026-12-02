#include "rwrumi_rviz/control_panel.hpp"

#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QVBoxLayout>

#include <unistd.h>

#include <pluginlib/class_list_macros.hpp>

namespace rwrumi_rviz
{

namespace
{
using diagnostic_msgs::msg::DiagnosticStatus;
using Clock = std::chrono::steady_clock;
constexpr double kFreshS = 2.0;   // supervisor messages older than this: not running

const char * color(uint8_t level)
{
  switch (level) {
    case DiagnosticStatus::OK: return "#2ea043";
    case DiagnosticStatus::WARN: return "#d29922";
    case DiagnosticStatus::ERROR: return "#e5534b";
    default: return "#8b949e";
  }
}

std::string value(const DiagnosticStatus & status, const std::string & key)
{
  for (const auto & kv : status.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return "";
}

double age_s(Clock::time_point t)
{
  return std::chrono::duration<double>(Clock::now() - t).count();
}
}  // namespace

ControlPanel::ControlPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * layout = new QVBoxLayout(this);

  auto * parts_box = new QGroupBox("Parts");
  auto * parts_layout = new QVBoxLayout(parts_box);
  waiting_ = new QLabel("Waiting for the supervisor (teleop.launch.py)…");
  waiting_->setWordWrap(true);
  parts_layout->addWidget(waiting_);
  grid_ = new QGridLayout();
  grid_->setColumnStretch(1, 1);
  parts_layout->addLayout(grid_);
  layout->addWidget(parts_box);

  auto * glove_box = new QGroupBox("Glove");
  auto * glove = new QVBoxLayout(glove_box);
  zero_ = button("Zero glove", "Hold the glove in ORCA's zero pose, then press: the pose you hold becomes 0° "
    "for every joint (takes 1 s).");
  zero_->setMinimumHeight(40);
  zero_->setStyleSheet("QPushButton { font-weight: bold; font-size: 14px; }");
  glove->addWidget(zero_);
  auto * zero_text = new QLabel("Hold ORCA's zero pose (fingers straight and together, thumb at rest) and press: "
    "that pose becomes 0°. The glove also zeroes itself on its first second after Start.");
  zero_text->setWordWrap(true);
  zero_text->setStyleSheet("color: #8b949e; font-size: 11px;");
  glove->addWidget(zero_text);
  layout->addWidget(glove_box);

  auto * orca_box = new QGroupBox("ORCA hand");
  auto * orca = new QHBoxLayout(orca_box);
  enable_ = button("Enable ORCA", "Torque on: the ORCA moves from where it is to the glove's pose.");
  disable_ = button("Disable ORCA", "Torque off: the fingers go limp.");
  for (auto * b : {enable_, disable_}) {
    orca->addWidget(b);
  }
  layout->addWidget(orca_box);

  stop_all_ = new QPushButton("STOP ALL");
  stop_all_->setMinimumHeight(44);
  stop_all_->setStyleSheet(
    "QPushButton { background: #c93c37; color: white; font-weight: bold; font-size: 15px; border-radius: 6px; }"
    "QPushButton:pressed { background: #a32d29; }");
  stop_all_->setToolTip("Stops every part (the ORCA driver turns the torque off). Start them again with Start.");
  layout->addWidget(stop_all_);

  message_ = new QLabel("");
  message_->setWordWrap(true);
  layout->addWidget(message_);
  auto * note = new QLabel("Closing RViz stops everything.");
  note->setStyleSheet("color: #8b949e; font-size: 11px;");
  layout->addWidget(note);
  layout->addStretch(1);

  connect(zero_, &QPushButton::clicked, this, [this] {call("/umi/glove/zero", "Zero glove");});
  connect(enable_, &QPushButton::clicked, this, [this] {call_enable(true);});
  connect(disable_, &QPushButton::clicked, this, [this] {call_enable(false);});
  connect(stop_all_, &QPushButton::clicked, this, [this] {call("/umi/control/stop_all", "STOP ALL");});

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &ControlPanel::refresh);
}

QPushButton * ControlPanel::button(const QString & text, const QString & tip)
{
  auto * b = new QPushButton(text);
  b->setToolTip(tip);
  return b;
}

ControlPanel::~ControlPanel()
{
  timer_->stop();
  // everything created here goes before this library is unloaded
  triggers_.clear();
  enable_client_.reset();
  parts_sub_.reset();
  if (executor_ && node_) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  node_.reset();
}

void ControlPanel::onInitialize()
{
  rclcpp::NodeOptions options;
  options.start_parameter_services(false).start_parameter_event_publisher(false);
  node_ = std::make_shared<rclcpp::Node>("rwrumi_control_panel_" + std::to_string(getpid()), options);
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  std::weak_ptr<Inbox> inbox = inbox_;
  parts_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/umi/control/parts", 10, [inbox](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
      if (auto in = inbox.lock()) {
        std::lock_guard<std::mutex> lock(in->mutex);
        in->parts = *msg;
        in->parts_time = Clock::now();
      }
    });
  enable_client_ = node_->create_client<std_srvs::srv::SetBool>("/umi/orca/enable");
  timer_->start(100);
  refresh();
}

void ControlPanel::say(const QString & text, bool ok)
{
  message_->setText(text);
  message_->setStyleSheet(ok ? "" : "color: #e5534b;");
}

void ControlPanel::call(const std::string & service, const std::string & what)
{
  if (!node_) {
    return;
  }
  auto & client = triggers_[service];
  if (!client) {
    client = node_->create_client<std_srvs::srv::Trigger>(service);
  }
  if (!client->service_is_ready()) {
    say(QString::fromStdString(what + ": not available (is that part running?)"), false);
    return;
  }
  std::weak_ptr<Inbox> inbox = inbox_;
  client->async_send_request(
    std::make_shared<std_srvs::srv::Trigger::Request>(),
    [inbox, what](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
      auto in = inbox.lock();
      if (!in) {
        return;
      }
      auto response = future.get();
      std::lock_guard<std::mutex> lock(in->mutex);
      in->replies.emplace_back(what + ": " + response->message, response->success);
    });
  say(QString::fromStdString(what + "…"), true);
}

void ControlPanel::call_enable(bool on)
{
  if (!node_) {
    return;
  }
  if (!enable_client_->service_is_ready()) {
    say("ORCA driver not running", false);
    return;
  }
  if (on) {
    auto answer = QMessageBox::question(
      this, "Enable the ORCA?",
      "The torque turns on and the ORCA moves from where it is to the glove's pose "
      "(at most 150°/s, wrist held at 0°).\n\nKeep your hands clear of the ORCA.",
      QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
    if (answer != QMessageBox::Yes) {
      return;
    }
  }
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = on;
  std::weak_ptr<Inbox> inbox = inbox_;
  const std::string what = on ? "Enable ORCA" : "Disable ORCA";
  enable_client_->async_send_request(
    request, [inbox, what](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
      if (auto in = inbox.lock()) {
        auto response = future.get();
        std::lock_guard<std::mutex> lock(in->mutex);
        in->replies.emplace_back(what + ": " + response->message, response->success);
      }
    });
  say(QString::fromStdString(what + "…"), true);
}

void ControlPanel::rebuild_rows(const diagnostic_msgs::msg::DiagnosticArray & parts)
{
  for (auto & row : rows_) {
    for (QWidget * w : std::initializer_list<QWidget *>{row.light, row.title, row.detail, row.button}) {
      grid_->removeWidget(w);
      w->deleteLater();
    }
  }
  rows_.clear();
  int r = 0;
  for (const auto & status : parts.status) {
    Row row;
    row.key = status.name;
    row.light = new QLabel("●");
    row.light->setFixedWidth(18);
    row.title = new QLabel(QString("<b>%1</b>").arg(QString::fromStdString(status.hardware_id).toHtmlEscaped()));
    row.detail = new QLabel("");
    row.detail->setWordWrap(true);
    row.detail->setStyleSheet("color: #8b949e; font-size: 11px;");
    const QString hint = QString::fromStdString(value(status, "hint"));
    row.title->setToolTip(hint);
    row.detail->setToolTip(hint);
    row.button = new QPushButton("Start");
    row.button->setFixedWidth(64);
    const std::string key = status.name;
    connect(row.button, &QPushButton::clicked, this, [this, key] {
        const auto state = states_[key];
        const bool running = state == "running" || state == "stopping";
        call("/umi/control/" + key + (running ? "/stop" : "/start"), (running ? "Stop " : "Start ") + key);
      });
    grid_->addWidget(row.light, 2 * r, 0, Qt::AlignTop);
    grid_->addWidget(row.title, 2 * r, 1);
    grid_->addWidget(row.detail, 2 * r + 1, 1);
    grid_->addWidget(row.button, 2 * r, 2, 2, 1, Qt::AlignTop);
    rows_.push_back(row);
    ++r;
  }
}

void ControlPanel::refresh()
{
  if (executor_ && rclcpp::ok()) {
    try {
      executor_->spin_some(std::chrono::milliseconds(5));   // subscriptions and service answers
    } catch (const std::exception &) {
    }
  }
  std::optional<diagnostic_msgs::msg::DiagnosticArray> parts;
  bool parts_fresh;
  std::deque<std::pair<std::string, bool>> replies;
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    parts = inbox_->parts;
    parts_fresh = parts && age_s(inbox_->parts_time) < kFreshS;
    replies.swap(inbox_->replies);
  }
  for (const auto & [text, ok] : replies) {
    say(QString::fromStdString(text), ok);
  }

  if (parts) {
    bool same = parts->status.size() == rows_.size();
    for (size_t i = 0; same && i < rows_.size(); ++i) {
      same = rows_[i].key == parts->status[i].name;
    }
    if (!same) {
      rebuild_rows(*parts);
    }
    for (size_t i = 0; i < rows_.size(); ++i) {
      const auto & status = parts->status[i];
      const std::string state = parts_fresh ? value(status, "state") : "unknown";
      states_[status.name] = state;
      auto & row = rows_[i];
      row.light->setStyleSheet(
        QString("color: %1; font-size: 16px;").arg(color(parts_fresh ? status.level : DiagnosticStatus::STALE)));
      row.detail->setText(QString::fromStdString(parts_fresh ? status.message : "no answer from the supervisor"));
      const bool running = state == "running" || state == "stopping";
      row.button->setText(running ? "Stop" : "Start");
      row.button->setEnabled(parts_fresh && state != "stopping");
    }
  }
  waiting_->setVisible(!parts_fresh);
  stop_all_->setEnabled(parts_fresh);
  zero_->setEnabled(states_["glove"] == "running");
  enable_->setEnabled(states_["orca"] == "running");
  disable_->setEnabled(states_["orca"] == "running");
}

}  // namespace rwrumi_rviz

PLUGINLIB_EXPORT_CLASS(rwrumi_rviz::ControlPanel, rviz_common::Panel)
