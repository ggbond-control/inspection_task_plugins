#include "executors/algorithm_result_media_manager.hpp"

#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gtest/gtest.h>

namespace inspection_task_hub {
namespace {

class OneShotImageServer {
 public:
  OneShotImageServer() {
    socket_ = ::socket(AF_INET, SOCK_STREAM, 0);
    EXPECT_GE(socket_, 0);
    int reuse = 1;
    ::setsockopt(socket_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;
    EXPECT_EQ(::bind(socket_, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
    EXPECT_EQ(::listen(socket_, 1), 0);
    socklen_t size = sizeof(address);
    EXPECT_EQ(::getsockname(socket_, reinterpret_cast<sockaddr*>(&address), &size), 0);
    port_ = ntohs(address.sin_port);
    thread_ = std::thread([this]() {
      const int client = ::accept(socket_, nullptr, nullptr);
      if (client < 0) return;
      char request[1024];
      (void)::recv(client, request, sizeof(request), 0);
      const std::string image("\xff\xd8\xff\xe0test-image\xff\xd9", 16);
      const std::string headers =
          "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: " +
          std::to_string(image.size()) + "\r\nConnection: close\r\n\r\n";
      (void)::send(client, headers.data(), headers.size(), 0);
      (void)::send(client, image.data(), image.size(), 0);
      ::close(client);
    });
  }

  ~OneShotImageServer() {
    if (thread_.joinable()) thread_.join();
    if (socket_ >= 0) ::close(socket_);
  }

  std::string url() const {
    return "http://127.0.0.1:" + std::to_string(port_) + "/result.jpg";
  }

 private:
  int socket_{-1};
  uint16_t port_{0};
  std::thread thread_;
};

}  // namespace

TEST(AlgorithmResultMediaManagerTest, SavesIntoIdentifiedDirectoryAndDeduplicates) {
  const auto root =
      std::filesystem::temp_directory_path() / "algorithm_result_media_manager_test";
  std::filesystem::remove_all(root);
  int download_count = 0;
  AlgorithmResultMediaManager manager(
      [&download_count](const AlgorithmResultMediaManager::Request& request,
                        const AlgorithmResultMediaManager::Config&,
                        const std::string& destination) {
        ++download_count;
        std::filesystem::create_directories(destination);
        const auto result_path = std::filesystem::path(destination) / "result.jpg";
        std::ofstream(result_path, std::ios::binary) << "\xff\xd8\xfftest";
        AlgorithmResultMediaManager::Result result;
        result.success = true;
        result.source_url = request.image_url;
        result.local_path = result_path.string();
        return result;
      });
  AlgorithmResultMediaManager::Config config;
  config.output_directory = root.string();
  manager.configure(config);

  AlgorithmResultMediaManager::Request request;
  request.algorithm_code = "cableDamageDetect";
  request.request_id = "req-403/unsafe";
  request.sequence = 1;
  request.image_url = "http://algorithm/images/result.jpg";
  std::mutex mutex;
  std::condition_variable condition;
  bool completed = false;
  AlgorithmResultMediaManager::Result saved;
  EXPECT_EQ(manager.submit(request, [&](AlgorithmResultMediaManager::Result result) {
              {
                std::lock_guard<std::mutex> lock(mutex);
                saved = std::move(result);
                completed = true;
              }
              condition.notify_one();
            }),
            AlgorithmResultMediaManager::SubmitStatus::QUEUED);
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(2), [&]() { return completed; }));
  }
  EXPECT_TRUE(saved.success);
  EXPECT_TRUE(std::filesystem::is_regular_file(saved.local_path));
  EXPECT_EQ(std::filesystem::path(saved.local_path).parent_path().filename().string().find(
                "algorithm_result_cableDamageDetect_"), 0u);
  EXPECT_NE(saved.local_path.find("_req-403unsafe_seq0001/"), std::string::npos);
  EXPECT_EQ(manager.submit(request, [](auto) {}),
            AlgorithmResultMediaManager::SubmitStatus::COMPLETED);
  EXPECT_EQ(download_count, 1);
  manager.shutdown();
  std::filesystem::remove_all(root);
}

TEST(AlgorithmResultMediaManagerTest, EvictsOldestCompletedKeysAfterLimit) {
  using Status = AlgorithmResultMediaManager::SubmitStatus;
  constexpr uint32_t completed_limit = 1024;
  constexpr uint32_t submitted_count = completed_limit + 6;
  std::mutex mutex;
  std::condition_variable condition;
  uint32_t completed_count = 0;
  AlgorithmResultMediaManager manager([](const auto&, const auto&, const auto&) {
    return AlgorithmResultMediaManager::Result{};
  });
  AlgorithmResultMediaManager::Config config;
  config.output_directory = std::filesystem::temp_directory_path().string();
  manager.configure(config);

  AlgorithmResultMediaManager::Request request;
  request.request_id = "deduplication-limit";
  for (request.sequence = 0; request.sequence < submitted_count; ++request.sequence) {
    ASSERT_EQ(manager.submit(request, [&](auto) {
                {
                  std::lock_guard<std::mutex> lock(mutex);
                  ++completed_count;
                }
                condition.notify_one();
              }),
              Status::QUEUED);
  }
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(5),
                                   [&]() { return completed_count == submitted_count; }));
  }

  for (request.sequence = submitted_count - completed_limit;
       request.sequence < submitted_count; ++request.sequence) {
    ASSERT_EQ(manager.submit(request, {}), Status::COMPLETED) << request.sequence;
  }
  for (request.sequence = 0; request.sequence < submitted_count - completed_limit;
       ++request.sequence) {
    EXPECT_EQ(manager.submit(request, {}), Status::QUEUED) << request.sequence;
  }
}

TEST(AlgorithmResultMediaManagerTest, ReportsDisabledWithoutCreatingFiles) {
  AlgorithmResultMediaManager manager;
  AlgorithmResultMediaManager::Config config;
  config.enabled = false;
  config.output_directory = "/tmp/unused_algorithm_result_media";
  manager.configure(config);
  AlgorithmResultMediaManager::Request request;
  request.request_id = "disabled";
  request.image_url = "http://algorithm/result.jpg";
  EXPECT_EQ(manager.submit(request, [](auto) {}),
            AlgorithmResultMediaManager::SubmitStatus::DISABLED);
}

TEST(AlgorithmResultMediaManagerTest, DownloadsImageOverHttp) {
  const auto root =
      std::filesystem::temp_directory_path() / "algorithm_result_media_http_test";
  std::filesystem::remove_all(root);
  OneShotImageServer server;
  AlgorithmResultMediaManager manager;
  AlgorithmResultMediaManager::Config config;
  config.output_directory = root.string();
  config.max_attempts = 1;
  manager.configure(config);
  AlgorithmResultMediaManager::Request request;
  request.algorithm_code = "cableDamageDetect";
  request.request_id = "http-test";
  request.sequence = 2;
  request.image_url = server.url();

  std::mutex mutex;
  std::condition_variable condition;
  bool completed = false;
  AlgorithmResultMediaManager::Result downloaded;
  ASSERT_EQ(manager.submit(request, [&](AlgorithmResultMediaManager::Result result) {
              {
                std::lock_guard<std::mutex> lock(mutex);
                downloaded = std::move(result);
                completed = true;
              }
              condition.notify_one();
            }),
            AlgorithmResultMediaManager::SubmitStatus::QUEUED);
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(condition.wait_for(lock, std::chrono::seconds(2), [&]() { return completed; }));
  }
  EXPECT_TRUE(downloaded.success) << downloaded.error;
  EXPECT_TRUE(std::filesystem::is_regular_file(downloaded.local_path));
  EXPECT_EQ(std::filesystem::path(downloaded.local_path).filename(), "result.jpg");
  manager.shutdown();
  std::filesystem::remove_all(root);
}

}  // namespace inspection_task_hub
