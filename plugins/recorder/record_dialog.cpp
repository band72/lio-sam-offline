#include "record_dialog.hpp"

#include <QComboBox>
#include <QDateTime>
#include <QDir>
#include <QFileDialog>
#include <QFormLayout>
#include <QFutureWatcher>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QVBoxLayout>
#include <QtConcurrent>
#include <memory>

#include "sensors.hpp"

namespace lio_sam_offline {

RecordDialog::RecordDialog(const QString& folder, QWidget* parent, bool searchNow) : QDialog(parent), folder_(folder) {
  setWindowTitle("Record from Ouster");
  auto* column = new QVBoxLayout(this);
  auto* form = new QFormLayout;
  const auto button = [](const char* name, const QString& text) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setAutoDefault(false);
    return b;
  };
  const auto line = [&](const QString& label, std::initializer_list<QWidget*> widgets) {
    auto* row = new QHBoxLayout;
    for (auto* w : widgets) row->addWidget(w, w == *widgets.begin());
    form->addRow(label, row);
  };

  address_ = new QComboBox;
  address_->setObjectName("scannerAddress");
  address_->setEditable(true);
  address_->setInsertPolicy(QComboBox::NoInsert);
  address_->lineEdit()->setPlaceholderText("such as 192.168.1.50 or os1-991900000000.local");
  connect_ = button("connectScanner", "Connect");
  search_ = button("searchScanner", "Search");
  line("Scanner", {address_, connect_, search_});
  scanner_ = new QLabel;
  scanner_->setObjectName("scannerInfo");
  scanner_->setWordWrap(true);
  form->addRow({}, scanner_);

  name_ = new QLineEdit(newName());
  name_->setObjectName("recordingFile");
  browse_ = button("browseRecording", "Browse…");
  line("Save as", {name_, browse_});
  place_ = new QComboBox;
  place_->setObjectName("recordingSettings");
  place_->setToolTip("The settings for building the map afterwards. They change nothing in the recording.");
  form->addRow("Settings for the map", place_);
  column->addLayout(form);

  auto* advice = new QLabel(
      "Keep the scanner still for the first 3 seconds, with nobody moving close to it. The map begins with what it sees then. "
      "After that, move slowly.");
  advice->setWordWrap(true);
  column->addWidget(advice);
  status_ = new QLabel;
  status_->setObjectName("recordingStatus");
  status_->setWordWrap(true);
  status_->setMinimumHeight(3 * status_->fontMetrics().height());
  status_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  column->addWidget(status_);
  column->addStretch();

  auto* buttons = new QHBoxLayout;
  start_ = button("startRecording", "Start recording");
  open_ = button("openRecording", "Open recording");
  close_ = button("closeRecorder", "Close");
  buttons->addWidget(start_);
  buttons->addStretch();
  buttons->addWidget(open_);
  buttons->addWidget(close_);
  column->addLayout(buttons);
  resize(620, 360);

  connect(search_, &QPushButton::clicked, this, &RecordDialog::search);
  connect(connect_, &QPushButton::clicked, this, [this] { connectTo(address_->currentText()); });
  connect(address_->lineEdit(), &QLineEdit::returnPressed, this, [this] { connectTo(address_->currentText()); });
  connect(address_, QOverload<int>::of(&QComboBox::activated), this, [this] { connectTo(address_->currentText()); });
  // What is written there is no longer the scanner that was asked.
  connect(address_, &QComboBox::editTextChanged, this, [this](const QString& text) {
    if (busy_ || receiver_ || !sensor_ || text.trimmed() == sensor_->address) return;
    sensor_.reset();
    scanner_->setText("Click Connect.");
    update();
  });
  connect(browse_, &QPushButton::clicked, this, &RecordDialog::browse);
  connect(start_, &QPushButton::clicked, this, &RecordDialog::startOrStop);
  connect(open_, &QPushButton::clicked, this, &QDialog::accept);
  connect(close_, &QPushButton::clicked, this, &RecordDialog::reject);
  thread_.setObjectName("Ouster receiver");
  update();
  if (searchNow) search();
}

RecordDialog::~RecordDialog() {
  if (receiver_) QMetaObject::invokeMethod(receiver_, &OusterReceiver::stop, Qt::BlockingQueuedConnection);
  thread_.quit();
  thread_.wait();
}

QString RecordDialog::newName() const {
  return QDir(folder_).filePath("ouster-" + QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss") + ".mcap");
}

QString RecordDialog::model() const { return place_->currentData().toString(); }

template <class T>
void RecordDialog::inBackground(const QString& what, std::function<T()> work, std::function<void(T)> done) {
  struct Outcome {
    std::optional<T> value;
    QString error;
  };
  using Result = std::shared_ptr<Outcome>;
  busy_ = true;
  scanner_->setText(what);
  update();
  // Belongs to this dialog, so closing it drops the result.
  auto* watcher = new QFutureWatcher<Result>(this);
  connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher, done] {
    const Result r = watcher->result();
    watcher->deleteLater();
    busy_ = false;
    if (r->value)
      done(std::move(*r->value));
    else
      scanner_->setText(r->error);
    update();
  });
  watcher->setFuture(QtConcurrent::run([work]() -> Result {
    auto r = std::make_shared<Outcome>();
    try {
      r->value = work();
    } catch (const std::exception& e) {
      r->error = QString::fromUtf8(e.what());
    }
    return r;
  }));
}

void RecordDialog::search() {
  if (busy_ || receiver_) return;
  sensor_.reset();
  inBackground<std::vector<FoundOuster>>(
      "Searching the network …", [] { return findOusters(); },
      [this](auto found) {
        if (found.empty())
          return scanner_->setText(
              "No scanner found. Check its power and network cable, and that this computer has an address in the scanner's network. "
              "If you know its address, type it and click Connect.");
        address_->clear();
        for (const auto& f : found) {
          address_->addItem(f.address);
          address_->setItemData(address_->count() - 1, f.name, Qt::ToolTipRole);
        }
        if (found.size() == 1) return connectTo(found.front().address);
        scanner_->setText(QString("Found %1 scanners. Choose one.").arg(found.size()));
      });
}

void RecordDialog::connectTo(const QString& address) {
  if (busy_ || receiver_) return;
  sensor_.reset();
  address_->setEditText(address);
  inBackground<OusterInfo>(
      "Connecting to " + address + " …", [address] { return readOuster(address); }, [this](OusterInfo s) { connected(s); });
}

void RecordDialog::connected(const OusterInfo& s) {
  sensor_ = s;
  scanner_->setText(
      QString("<b>Connected</b>: %1, serial number %2, firmware %3, %4 channels, %5%6")
          .arg(s.model.toHtmlEscaped(), s.serial.toHtmlEscaped(), s.firmware.toHtmlEscaped())
          .arg(s.format.rings())
          .arg(s.mode.toHtmlEscaped(),
               s.sendsHere() ? QString() : ".<br>It sends its data to " + s.sendsTo.toHtmlEscaped() + ", not to this computer."));
  const QString before = model();
  place_->clear();
  const std::string own = "ouster/os" + std::to_string(s.format.rings());
  // What is recorded here holds the scanner's own IMU, so settings for another IMU do not suit it.
  for (const auto& p : sensorPresets())
    if ((p.name == own || p.name.rfind(own + "-", 0) == 0) && presetConfig(p.name).imuTopic == "/ouster/imu")
      place_->addItem(QString::fromStdString(p.label), QString::fromStdString(p.name));
  const int same = place_->findData(before), usual = place_->findData(QString::fromStdString(own));
  place_->setCurrentIndex(same >= 0 ? same : usual);
}

void RecordDialog::browse() {
  const auto file = QFileDialog::getSaveFileName(this, "Save the recording as", name_->text(), "Recordings (*.mcap)", nullptr,
                                                 QFileDialog::DontConfirmOverwrite);  // it never replaces one
  if (!file.isEmpty()) name_->setText(file.endsWith(".mcap", Qt::CaseInsensitive) ? file : file + ".mcap");
}

void RecordDialog::startOrStop() {
  if (receiver_) {
    start_->setEnabled(false);
    say("Ending the file …");
    QMetaObject::invokeMethod(receiver_, &OusterReceiver::stop);
    return;
  }
  if (busy_ || !sensor_) return;
  QString file = QDir::cleanPath(name_->text().trimmed());
  if (!file.endsWith(".mcap", Qt::CaseInsensitive)) file += ".mcap";
  const QFileInfo at(file);
  if (name_->text().trimmed().isEmpty() || !at.isAbsolute() || !at.dir().exists())
    return say("Choose a folder that exists.", true);
  if (at.exists()) return say(at.fileName() + " exists already. Choose another name.", true);
  file_ = file;
  if (sensor_->sendsHere()) return startReceiving();
  const auto yes = QMessageBox::question(
      this, "Record from Ouster",
      QString(
          "The scanner sends its data to %1. Make it send to this computer, %2?\n\nThis takes up to 30 seconds and lasts until the "
          "scanner loses power. Until then, whatever used its data before gets nothing.")
          .arg(sensor_->sendsTo.isEmpty() ? QString("nobody") : sensor_->sendsTo, sensor_->here));
  if (yes != QMessageBox::Yes) return;
  inBackground<OusterInfo>(
      "Setting the scanner. This takes up to 30 seconds …", [s = *sensor_] { return sendHere(s); },
      [this](OusterInfo s) {
        connected(s);
        startReceiving();
      });
}

void RecordDialog::startReceiving() {
  receiver_ = new OusterReceiver(*sensor_, file_);
  receiver_->moveToThread(&thread_);
  connect(&thread_, &QThread::finished, receiver_, &QObject::deleteLater);
  connect(receiver_, &OusterReceiver::status, this, &RecordDialog::showStatus);
  connect(receiver_, &OusterReceiver::ended, this, &RecordDialog::ended);
  thread_.start(QThread::HighPriority);
  QMetaObject::invokeMethod(receiver_, &OusterReceiver::start);
  say("Starting …");
  update();
}

void RecordDialog::showStatus(const Received& r) {
  if (!receiver_ || !start_->isEnabled()) return;
  if (r.silence > 3000)
    return say(QString("Nothing has come from the scanner for %1 s. Check its cable and power.").arg(r.silence / 1000), true);
  say(QString("<b>Recording</b>: %1 s, %2 scans, %3 MB from the scanner")
          .arg(r.counts.seconds, 0, 'f', 0)
          .arg(r.counts.scans)
          .arg(double(r.bytes) * 1e-6, 0, 'f', 0));
}

void RecordDialog::ended(const Received& r, const QString& problem) {
  receiver_ = nullptr;  // deleted with its thread's end
  thread_.quit();
  thread_.wait();
  const bool any = QFileInfo::exists(file_) && r.counts.scans > 0 && r.counts.imu > 0;
  if (any) {
    const auto& c = r.counts;
    QString text = QString("Recorded %1 s, %2 scans and %3 IMU samples, %4 MB, in %5.")
                       .arg(c.seconds, 0, 'f', 0)
                       .arg(c.scans)
                       .arg(c.imu)
                       .arg(double(QFileInfo(file_).size()) * 1e-6, 0, 'f', 0)
                       .arg(QDir::toNativeSeparators(file_).toHtmlEscaped());
    if (c.lostData())
      text +=
          QString("<br><b>Some data was lost on the way</b>: %1 scans have gaps, and the longest gap in the IMU data is %2 s.")
              .arg(c.scans - c.whole)
              .arg(c.longestImuGap, 0, 'f', 2);
    if (!problem.isEmpty()) text = problem.toHtmlEscaped() + "<br>" + text;
    say(text, !problem.isEmpty() || c.lostData());
    name_->setText(newName());
  } else {
    file_.clear();
    say(problem.toHtmlEscaped(), true);
  }
  update();
  if (closing_) QDialog::reject();
}

void RecordDialog::reject() {
  if (closing_) return;
  if (receiver_) {
    if (QMessageBox::question(this, "Record from Ouster", "Stop recording? What was recorded so far stays in the file.") !=
        QMessageBox::Yes)
      return;
    if (receiver_) {  // it may have ended while the question was open
      closing_ = true;
      if (start_->isEnabled()) startOrStop();
      return;
    }
  }
  QDialog::reject();
}

void RecordDialog::say(const QString& text, bool problem) {
  status_->setText(problem ? "<span style='color:#c62828'>" + text + "</span>" : text);
}

void RecordDialog::update() {
  const bool idle = !busy_ && !receiver_;
  for (auto* w : std::initializer_list<QWidget*>{address_, connect_, search_, name_, browse_}) w->setEnabled(idle);
  place_->setEnabled(place_->count() > 1);
  start_->setEnabled(receiver_ || (idle && sensor_));
  start_->setText(receiver_ ? "Stop recording" : "Start recording");
  open_->setEnabled(idle && !file_.isEmpty() && QFileInfo::exists(file_));
}

}  // namespace lio_sam_offline
