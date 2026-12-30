#include "ouster_sensor.hpp"

#include <QDateTime>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkInterface>
#include <QNetworkProxy>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QStorageInfo>
#include <QTcpSocket>
#include <QThread>
#include <QTimer>
#include <QUdpSocket>
#include <QUrl>
#include <QtEndian>
#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

constexpr qint64 kLeastSpace = 500'000'000;  // bytes; also room to end the file
constexpr qint64 kPatience = 3000;           // ms

[[noreturn]] void fail(const QString& what) { throw std::runtime_error(what.toStdString()); }

QJsonObject get(const QString& address, const QString& path) {
  QNetworkAccessManager http;
  http.setProxy(QNetworkProxy::NoProxy);
  QNetworkRequest request(QUrl("http://" + address + "/api/v1/sensor/" + path));
  request.setTransferTimeout(10000);
  const std::unique_ptr<QNetworkReply> reply(http.get(request));
  QEventLoop wait;
  QObject::connect(reply.get(), &QNetworkReply::finished, &wait, &QEventLoop::quit);
  if (!reply->isFinished()) wait.exec();
  if (reply->error() != QNetworkReply::NoError)
    fail("No answer from an Ouster scanner at " + address + ": " + reply->errorString());
  return QJsonDocument::fromJson(reply->readAll()).object();
}

std::vector<double> numbers(const QJsonValue& list) {
  std::vector<double> out;
  for (const auto& v : list.toArray()) out.push_back(v.toDouble());
  return out;
}

qint64 now() {
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace

std::vector<FoundOuster> findOusters(int milliseconds) {
  // Multicast DNS: Ousters announce the service _roger._tcp.
  static const QByteArray service("\x06_roger\x04_tcp\x05local\x00", 19);
  const QByteArray question = QByteArray("\0\0\0\0\0\1\0\0\0\0\0\0", 12) + service + QByteArray("\0\x0c\x80\1", 4);
  std::vector<std::unique_ptr<QUdpSocket>> sockets;
  for (const auto& card : QNetworkInterface::allInterfaces()) {
    if (!card.flags().testFlag(QNetworkInterface::IsUp) || card.flags().testFlag(QNetworkInterface::IsLoopBack)) continue;
    for (const auto& entry : card.addressEntries()) {
      if (entry.ip().protocol() != QAbstractSocket::IPv4Protocol) continue;
      auto socket = std::make_unique<QUdpSocket>();
      socket->setProxy(QNetworkProxy::NoProxy);
      if (!socket->bind(entry.ip(), 0)) continue;
      socket->setMulticastInterface(card);
      socket->writeDatagram(question, QHostAddress("224.0.0.251"), 5353);
      sockets.push_back(std::move(socket));
    }
  }
  std::vector<FoundOuster> found;
  QElapsedTimer clock;
  clock.start();
  while (clock.elapsed() < milliseconds && !sockets.empty()) {
    for (const auto& socket : sockets) {
      while (socket->hasPendingDatagrams()) {
        QByteArray answer(int(socket->pendingDatagramSize()), 0);
        QHostAddress from;
        socket->readDatagram(answer.data(), answer.size(), &from);
        const QString address = QHostAddress(from.toIPv4Address()).toString();
        const auto known = [&](const FoundOuster& f) { return f.address == address; };
        if (!answer.contains(service.left(12)) || std::any_of(found.begin(), found.end(), known)) continue;
        // Its name, such as "Ouster Sensor 991900000000", after a byte with the length.
        const int at = int(answer.indexOf("Ouster"));
        found.push_back({address, at > 0 ? QString::fromUtf8(answer.mid(at, quint8(answer[at - 1]))) : QString("Ouster")});
      }
    }
    QThread::msleep(20);
    for (const auto& socket : sockets) socket->waitForReadyRead(1);
  }
  return found;
}

OusterInfo readOuster(const QString& typed) {
  OusterInfo s;
  s.address = typed.trimmed();
  const QUrl url("http://" + s.address);
  if (s.address.isEmpty() || !url.isValid() || url.host().isEmpty()) fail("Enter the scanner's address.");
  {
    QTcpSocket line;
    line.setProxy(QNetworkProxy::NoProxy);
    line.connectToHost(url.host(), quint16(url.port(80)), QIODevice::ReadWrite, QAbstractSocket::IPv4Protocol);
    if (!line.waitForConnected(5000)) fail("No scanner answers at " + s.address + ": " + line.errorString());
    s.ip = QHostAddress(line.peerAddress().toIPv4Address()).toString();
    s.here = QHostAddress(line.localAddress().toIPv4Address()).toString();
  }
  const auto info = get(s.address, "metadata/sensor_info"), config = get(s.address, "config");
  if (!info.contains("prod_line") || !config.contains("udp_port_lidar"))
    fail("What answers at " + s.address + " is not an Ouster scanner.");
  s.model = info["prod_line"].toString();
  s.serial = info["prod_sn"].toString();
  s.firmware = info["build_rev"].toString();
  s.mode = config["lidar_mode"].toString();
  s.sendsTo = config["udp_dest"].toString();
  s.lidarPort = config["udp_port_lidar"].toInt();
  s.imuPort = config["udp_port_imu"].toInt();
  const QString status = info["status"].toString();
  if (config["operating_mode"].toString() == "STANDBY") fail("The scanner is in standby. Set its operating mode to NORMAL.");
  if (status != "RUNNING") fail("The scanner is not running yet (" + status + "). Try again in a moment.");

  const auto beams = get(s.address, "metadata/beam_intrinsics"), data = get(s.address, "metadata/lidar_data_format");
  const QString profile = data["udp_profile_lidar"].toString();
  if (profile != "LEGACY")
    fail("The scanner sends its data as " + profile + ". Only LEGACY can be recorded; set udp_profile_lidar to it.");
  auto& f = s.format;
  f.columns = data["columns_per_frame"].toInt();
  f.columnsPerPacket = data["columns_per_packet"].toInt();
  f.columnsUsed = f.columns;
  if (const auto window = data["column_window"].toArray(); window.size() == 2 && f.columns > 0)
    f.columnsUsed = (window[1].toInt() - window[0].toInt() + f.columns) % f.columns + 1;
  f.beamOrigin = beams["lidar_origin_to_beam_origin_mm"].toDouble() * 1e-3;
  f.up = numbers(beams["beam_altitude_angles"]);
  f.side = numbers(beams["beam_azimuth_angles"]);
  if (f.columns <= 0 || f.columnsPerPacket <= 0 || f.up.empty() || f.up.size() != f.side.size() ||
      f.rings() != data["pixels_per_column"].toInt())
    fail("The scanner's description of its beams cannot be read.");
  return s;
}

OusterInfo sendHere(const OusterInfo& sensor) {
  // Without save_config_params, which would make it last.
  get(sensor.address, "cmd/set_config_param?args=udp_dest%20" + sensor.here);
  get(sensor.address, "cmd/reinitialize");
  std::string problem;
  for (int i = 0; i < 30; ++i) {
    QThread::sleep(1);
    try {
      const auto s = readOuster(sensor.address);
      if (s.sendsHere()) return s;
      problem = "The scanner still sends to " + s.sendsTo.toStdString() + ".";
    } catch (const std::exception& e) {
      problem = e.what();
    }
  }
  throw std::runtime_error("The scanner did not start again within 30 s. " + problem);
}

OusterReceiver::OusterReceiver(const OusterInfo& sensor, const QString& file) : sensor_(sensor), file_(file), buffer_(65536) {
  qRegisterMetaType<Received>();
}
OusterReceiver::~OusterReceiver() = default;

void OusterReceiver::start() {
  if (QFileInfo::exists(file_)) {
    ended_ = true;  // leaves that file alone
    emit ended(received_, file_ + " exists already. Choose another name.");
    return;
  }
  try {
    recording_ = std::make_unique<OusterRecording>(file_.toStdString(), sensor_.format);
  } catch (const std::exception& e) {
    return end(QString::fromUtf8(e.what()));
  }
  const auto listen = [this](int port, bool lidar) -> QUdpSocket* {
    auto* socket = new QUdpSocket(this);
    socket->setProxy(QNetworkProxy::NoProxy);
    if (!socket->bind(QHostAddress(sensor_.here), quint16(port), QAbstractSocket::DontShareAddress)) {
      end(QString("Port %1 is in use, perhaps by another program that listens to the scanner: %2")
              .arg(port)
              .arg(socket->errorString()));
      return nullptr;
    }
    socket->setSocketOption(QAbstractSocket::ReceiveBufferSizeSocketOption, 32 << 20);  // seconds, while the disk is busy
    connect(socket, &QUdpSocket::readyRead, this, [this, socket, lidar] { read(socket, lidar); });
    return socket;
  };
  if (!(lidar_ = listen(sensor_.lidarPort, true)) || !(imu_ = listen(sensor_.imuPort, false))) return;
  lastLidar_ = lastImu_ = now();
  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &OusterReceiver::check);
  timer_->start(200);
}

void OusterReceiver::read(QUdpSocket* socket, bool lidar) {
  const quint32 sensor = QHostAddress(sensor_.ip).toIPv4Address();
  const auto size = qint64(lidar ? sensor_.format.lidarPacket() : OusterFormat::kImuPacket);
  try {
    while (!ended_ && socket->hasPendingDatagrams()) {
      QHostAddress from;
      if (socket->readDatagram(buffer_.data(), qint64(buffer_.size()), &from) != size || from.toIPv4Address() != sensor) continue;
      const auto* packet = reinterpret_cast<const std::byte*>(buffer_.data());
      if (lidar) {
        using namespace std::chrono;
        recording_->addLidar(packet, duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count());
      } else {
        recording_->addImu(packet);
      }
      (lidar ? lastLidar_ : lastImu_) = now();
      received_.bytes += size;
    }
  } catch (const std::exception& e) {
    end("Recording ended: " + QString::fromUtf8(e.what()));
  }
}

void OusterReceiver::check() {
  received_.counts = recording_->counts();
  received_.silence = now() - std::min(lastLidar_, lastImu_);
  const auto& c = received_.counts;
  if (received_.silence > kPatience && (c.scans == 0 || c.imu == 0)) {  // now, not after a long walk
    const char* what = c.scans == 0 && c.imu == 0 ? "Nothing" : c.imu ? "No scans" : "No IMU data";
    QString text =
        QString("%1 arrived from the scanner on UDP ports %2 and %3. ").arg(what).arg(sensor_.lidarPort).arg(sensor_.imuPort);
#ifdef Q_OS_WIN
    text +=
        "Windows Firewall probably blocks it. If Windows asks about this program, choose Allow. If it no longer asks: Start, \"Allow an "
        "app through Windows Firewall\", Change settings, and tick lio-sam-viewer.exe for private and public networks. That needs an "
        "administrator. Then start again.";
#else
    text += "A firewall probably blocks it: allow these ports, then start again.";
#endif
    return end(text);
  }
  if (const QStorageInfo disk(QFileInfo(file_).path()); disk.isValid() && disk.bytesAvailable() < kLeastSpace)
    return end("Recording ended: the disk is nearly full.");
  emit status(received_);
}

void OusterReceiver::stop() { end({}); }

void OusterReceiver::end(QString problem) {
  if (ended_) return;
  ended_ = true;
  if (timer_) timer_->stop();
  if (recording_) {
    try {
      recording_->close();
    } catch (const std::exception& e) {
      if (problem.isEmpty()) problem = QString::fromUtf8(e.what());
    }
    received_.counts = recording_->counts();
    recording_.reset();
    if (received_.counts.scans == 0 || received_.counts.imu == 0) {
      QFile::remove(file_);
      if (problem.isEmpty()) problem = "Stopped before a scan was complete. Nothing was recorded.";
    }
  }
  for (auto* socket : {lidar_, imu_})
    if (socket) socket->close();
  emit ended(received_, problem);
}

}  // namespace lio_sam_offline
