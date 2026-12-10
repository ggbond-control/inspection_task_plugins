#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

namespace inspection_task_hub {

class AlgorithmResultMediaManager {
 public:
  struct Config {
    bool enabled{true};
    std::string output_directory;
    double connect_timeout_seconds{3.0};
    double request_timeout_seconds{30.0};
    size_t max_response_bytes{20U * 1024U * 1024U};
    int max_attempts{3};
  };

  struct Request {
    std::string algorithm_code;
    std::string request_id;
    uint32_t sequence{0};
    std::string image_url;
  };

  struct Result {
    bool success{false};
    std::string source_url;
    std::string local_path;
    std::string error;
  };

  enum class SubmitStatus {
    QUEUED,
    IN_PROGRESS,
    COMPLETED,
    DISABLED,
    STOPPED,
  };

  using CompletionCallback = std::function<void(Result)>;
  using DownloadOperation = std::function<Result(const Request&, const Config&, const std::string&)>;

  explicit AlgorithmResultMediaManager(DownloadOperation download_operation = {});
  ~AlgorithmResultMediaManager();

  AlgorithmResultMediaManager(const AlgorithmResultMediaManager&) = delete;
  AlgorithmResultMediaManager& operator=(const AlgorithmResultMediaManager&) = delete;

  void configure(const Config& config);
  SubmitStatus submit(const Request& request, CompletionCallback callback);
  void shutdown();

 private:
  enum class State { PENDING, RUNNING, COMPLETED };

  struct WorkItem {
    std::string key;
    Request request;
    CompletionCallback callback;
    std::string destination_directory;
  };

  static std::string request_key(const Request& request);
  static std::string result_directory_name(const Request& request);
  static Result download_http(const Request& request, const Config& config,
                              const std::string& destination_directory);
  void worker_loop();

  mutable std::mutex mutex_;
  std::condition_variable condition_;
  Config config_;
  DownloadOperation download_operation_;
  std::deque<WorkItem> queue_;
  std::unordered_map<std::string, State> states_;
  std::deque<std::string> completed_keys_;
  bool stopping_{false};
  std::thread worker_;
};

}  // namespace inspection_task_hub
