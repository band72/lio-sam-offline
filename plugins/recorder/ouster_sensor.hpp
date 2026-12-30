#pragma once
// Finds an Ouster on the network, asks it how it is set, and records what it sends.
#include <QObject>
#include <QString>
#include <memory>
#include <vector>

#include "ouster_recording.hpp"

class QTimer;
class QUdpSocket;

namespace lio_sam_offline {

struct FoundOuster {
  QString address, name;
};

struct OusterInfo {
  QString address;   // as given: an IP address or a name, and perhaps a port
  QString ip, here;  // of the sensor, and of this computer on the way to it
  QString model, serial, firmware, mode;
  QString sendsTo;  // where its data goes now
  int lidarPort = 0, imuPort = 0;
  OusterFormat format;

  bool sendsHere() const { return sendsTo == here; }
};

// These three wait for the network, so run them on another thread.
std::vector<FoundOuster> findOusters(int milliseconds = 1500);
// Throws std::runtime_error if there is no answer, or its data cannot be recorded.
OusterInfo readOuster(const QString& address);
// Makes the sensor send to this computer, until it loses power, and waits until it runs again. Throws as above.
OusterInfo sendHere(const OusterInfo& sensor);

struct Received {
  qint64 bytes = 0;    // from the sensor
  qint64 silence = 0;  // ms since scans or IMU data last came, whichever is worse
  OusterCounts counts;
};

// Runs on a thread of its own, so that a busy window loses no data.
class OusterReceiver : public QObject {
  Q_OBJECT
 public:
  OusterReceiver(const OusterInfo& sensor, const QString& file);
  ~OusterReceiver() override;

  void start();
  void stop();

 signals:
  void status(const lio_sam_offline::Received& so_far);
  // Once. `problem` is empty if all went well. Without any scan the file is gone; otherwise it holds what came.
  void ended(const lio_sam_offline::Received& all, const QString& problem);

 private:
  void read(QUdpSocket* socket, bool lidar);
  void check();
  void end(QString problem);

  const OusterInfo sensor_;
  const QString file_;
  std::unique_ptr<OusterRecording> recording_;
  QUdpSocket *lidar_ = nullptr, *imu_ = nullptr;
  QTimer* timer_ = nullptr;
  std::vector<char> buffer_;
  Received received_;
  qint64 lastLidar_ = 0, lastImu_ = 0;  // ms
  bool ended_ = false;
};

}  // namespace lio_sam_offline

Q_DECLARE_METATYPE(lio_sam_offline::Received)
