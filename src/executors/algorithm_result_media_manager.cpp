#include "executors/algorithm_result_media_manager.hpp"

#include <curl/curl.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <utility>

namespace inspection_task_hub {
namespace {

constexpr size_t kMaxCompletedKeys = 1024;

struct DownloadContext {
  std::ofstream stream;
  size_t bytes_written{0};
  size_t max_bytes{0};
  bool size_exceeded{false};
};

size_t write_download_data(char* data, size_t size, size_t count, void* user_data) {
  auto* context = static_cast<DownloadContext*>(user_data);
  const size_t bytes = size * count;
  if (bytes > context->max_bytes - std::min(context->bytes_written, context->max_bytes)) {
    context->size_exceeded = true;
    return 0;
  }
  context->stream.write(data, static_cast<std::streamsize>(bytes));
  if (!context->stream) return 0;
  context->bytes_written += bytes;
  return bytes;
}

std::string sanitize_component(const std::string& value) {
  std::string output;
  output.reserve(value.size());
  for (const unsigned char ch : value) {
    if (std::isalnum(ch) || ch == '-' || ch == '_') output += static_cast<char>(ch);
  }
  return output.empty() ? "unknown" : output;
}

std::string timestamp_component() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t raw = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&raw, &tm);
  std::ostringstream output;
  output << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return output.str();
}

std::string lowercase(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
  return value;
}

std::string image_extension(const std::string& url, const char* content_type) {
  std::string clean_url = url;
  const auto suffix = clean_url.find_first_of("?#");
  if (suffix != std::string::npos) clean_url.resize(suffix);
  std::string extension = lowercase(std::filesystem::path(clean_url).extension().string());
  if (extension == ".jpg" || extension == ".jpeg" || extension == ".png" ||
      extension == ".gif" || extension == ".bmp" || extension == ".webp") {
    return extension;
  }
  const std::string type = lowercase(content_type ? content_type : "");
  if (type.find("image/png") != std::string::npos) return ".png";
  if (type.find("image/gif") != std::string::npos) return ".gif";
  if (type.find("image/bmp") != std::string::npos) return ".bmp";
  if (type.find("image/webp") != std::string::npos) return ".webp";
  return ".jpg";
}

bool has_image_signature(const std::filesystem::path& path) {
  std::ifstream input(path, std::ios::binary);
  unsigned char header[12]{};
  input.read(reinterpret_cast<char*>(header), sizeof(header));
  const auto size = static_cast<size_t>(input.gcount());
  if (size >= 3 && header[0] == 0xff && header[1] == 0xd8 && header[2] == 0xff) return true;
  if (size >= 8 && header[0] == 0x89 && header[1] == 'P' && header[2] == 'N' &&
      header[3] == 'G' && header[4] == 0x0d && header[5] == 0x0a &&
      header[6] == 0x1a && header[7] == 0x0a) return true;
  if (size >= 6 && header[0] == 'G' && header[1] == 'I' && header[2] == 'F') return true;
  if (size >= 2 && header[0] == 'B' && header[1] == 'M') return true;
  return size >= 12 && header[0] == 'R' && header[1] == 'I' && header[2] == 'F' &&
         header[3] == 'F' && header[8] == 'W' && header[9] == 'E' &&
         header[10] == 'B' && header[11] == 'P';
}

}  // namespace

AlgorithmResultMediaManager::AlgorithmResultMediaManager(DownloadOperation download_operation)
    : download_operation_(download_operation ? std::move(download_operation) : download_http),
      worker_(&AlgorithmResultMediaManager::worker_loop, this) {}

AlgorithmResultMediaManager::~AlgorithmResultMediaManager() { shutdown(); }

void AlgorithmResultMediaManager::configure(const Config& config) {
  std::lock_guard<std::mutex> lock(mutex_);
  config_ = config;
  config_.connect_timeout_seconds = std::max(0.1, config.connect_timeout_seconds);
  config_.request_timeout_seconds =
      std::max(config_.connect_timeout_seconds, config.request_timeout_seconds);
  config_.max_response_bytes = std::max<size_t>(1024, config.max_response_bytes);
  config_.max_attempts = std::max(1, config.max_attempts);
}

AlgorithmResultMediaManager::SubmitStatus AlgorithmResultMediaManager::submit(
    const Request& request, CompletionCallback callback) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_) return SubmitStatus::STOPPED;
  if (!config_.enabled || config_.output_directory.empty()) return SubmitStatus::DISABLED;
  const std::string key = request_key(request);
  const auto existing = states_.find(key);
  if (existing != states_.end()) {
    return existing->second == State::COMPLETED ? SubmitStatus::COMPLETED
                                                : SubmitStatus::IN_PROGRESS;
  }
  const auto destination =
      std::filesystem::path(config_.output_directory) / result_directory_name(request);
  states_[key] = State::PENDING;
  queue_.push_back({key, request, std::move(callback), destination.string()});
  condition_.notify_one();
  return SubmitStatus::QUEUED;
}

void AlgorithmResultMediaManager::shutdown() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) return;
    stopping_ = true;
    queue_.clear();
  }
  condition_.notify_all();
  if (worker_.joinable()) worker_.join();
}

std::string AlgorithmResultMediaManager::request_key(const Request& request) {
  return request.request_id + ":" + std::to_string(request.sequence);
}

std::string AlgorithmResultMediaManager::result_directory_name(const Request& request) {
  std::ostringstream output;
  output << "algorithm_result_" << sanitize_component(request.algorithm_code) << '_'
         << timestamp_component() << '_' << sanitize_component(request.request_id)
         << "_seq" << std::setw(4) << std::setfill('0') << request.sequence;
  return output.str();
}

AlgorithmResultMediaManager::Result AlgorithmResultMediaManager::download_http(
    const Request& request, const Config& config, const std::string& destination_directory) {
  Result result;
  result.source_url = request.image_url;
  std::error_code filesystem_error;
  std::filesystem::create_directories(destination_directory, filesystem_error);
  if (filesystem_error) {
    result.error = "create result directory failed: " + filesystem_error.message();
    return result;
  }

  const auto partial_path = std::filesystem::path(destination_directory) / "result.part";
  std::string last_error;
  static const int curl_initialized = curl_global_init(CURL_GLOBAL_DEFAULT);
  if (curl_initialized != CURLE_OK) {
    result.error = "curl global initialization failed";
    return result;
  }
  for (int attempt = 1; attempt <= config.max_attempts; ++attempt) {
    DownloadContext context;
    context.max_bytes = config.max_response_bytes;
    context.stream.open(partial_path, std::ios::binary | std::ios::trunc);
    if (!context.stream) {
      result.error = "open result file failed";
      return result;
    }
    CURL* curl = curl_easy_init();
    if (!curl) {
      result.error = "curl_easy_init failed";
      return result;
    }
    curl_easy_setopt(curl, CURLOPT_URL, request.image_url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_download_data);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &context);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS,
                     static_cast<long>(config.connect_timeout_seconds * 1000.0));
    curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS,
                     static_cast<long>(config.request_timeout_seconds * 1000.0));
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_MAXREDIRS, 3L);
    curl_easy_setopt(curl, CURLOPT_PROTOCOLS_STR, "http,https");
    curl_easy_setopt(curl, CURLOPT_REDIR_PROTOCOLS_STR, "http,https");
    curl_easy_setopt(curl, CURLOPT_USERAGENT, "inspection-task-hub/1.0");
    const CURLcode code = curl_easy_perform(curl);
    long http_status = 0;
    char* content_type = nullptr;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_status);
    curl_easy_getinfo(curl, CURLINFO_CONTENT_TYPE, &content_type);
    const std::string extension = image_extension(request.image_url, content_type);
    curl_easy_cleanup(curl);
    context.stream.close();

    if (context.size_exceeded) {
      last_error = "algorithm result image exceeds size limit";
    } else if (code != CURLE_OK) {
      last_error = std::string("download failed: ") + curl_easy_strerror(code);
    } else if (http_status < 200 || http_status >= 300) {
      last_error = "download returned HTTP " + std::to_string(http_status);
    } else if (context.bytes_written == 0) {
      last_error = "download returned an empty image";
    } else if (!has_image_signature(partial_path)) {
      last_error = "downloaded content is not a supported image";
    } else {
      const auto final_path = std::filesystem::path(destination_directory) / ("result" + extension);
      std::filesystem::rename(partial_path, final_path, filesystem_error);
      if (!filesystem_error) {
        result.success = true;
        result.local_path = final_path.string();
        return result;
      }
      last_error = "finalize result image failed: " + filesystem_error.message();
    }
    std::filesystem::remove(partial_path, filesystem_error);
    if (attempt < config.max_attempts) {
      std::this_thread::sleep_for(std::chrono::milliseconds(250 * attempt));
    }
  }
  result.error = last_error;
  return result;
}

void AlgorithmResultMediaManager::worker_loop() {
  while (true) {
    WorkItem item;
    Config config;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait(lock, [this]() { return stopping_ || !queue_.empty(); });
      if (stopping_) return;
      item = std::move(queue_.front());
      queue_.pop_front();
      states_[item.key] = State::RUNNING;
      config = config_;
    }
    Result result = download_operation_(item.request, config, item.destination_directory);
    bool deliver = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      states_[item.key] = State::COMPLETED;
      completed_keys_.push_back(std::move(item.key));
      if (completed_keys_.size() > kMaxCompletedKeys) {
        states_.erase(completed_keys_.front());
        completed_keys_.pop_front();
      }
      deliver = !stopping_;
    }
    if (deliver && item.callback) item.callback(std::move(result));
  }
}

}  // namespace inspection_task_hub
