#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <boost/asio/dispatch.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/strand.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/websocket.hpp>

namespace simple_slam {

  namespace beast     = boost::beast;
  namespace http      = beast::http;
  namespace websocket = beast::websocket;
  namespace net       = boost::asio;
  using tcp           = boost::asio::ip::tcp;

  enum class WebBinaryType : uint8_t {
    GLOBAL_MAP    = 0x01,
    LOCAL_MAP     = 0x02,
    CURRENT_CLOUD = 0x03,
    PATH          = 0x04,
    GRID_MAP      = 0x05,
  };

  struct web_action_def_t {
    std::string id;
    std::string label;
    std::string style = "default"; // "default", "primary", "danger"
    std::string group = "actions";
  };

  struct web_log_entry_t {
    std::string level;
    std::string node;
    std::string msg;
  };

  struct web_server_config_t {
    std::string host      = "0.0.0.0";
    uint16_t port         = 8080;
    std::string web_root  = "";
    std::string app_name  = "simple_slam";
    size_t max_log_buffer = 500;
  };

  inline std::string escapeJsonString(const std::string& input) {
    std::string out;
    out.reserve(input.size() + 16);
    for (unsigned char c : input) {
      switch (c) {
        case '\"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b"; break;
        case '\f': out += "\\f"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
          if (c < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", c);
            out += buf;
          } else {
            out.push_back(static_cast<char>(c));
          }
          break;
      }
    }
    return out;
  }

  inline std::string extractJsonStringField(const std::string& json, const std::string& key) {
    const std::string pattern = "\"" + key + "\"";
    size_t key_pos            = json.find(pattern);
    if (key_pos == std::string::npos) return "";
    size_t colon_pos = json.find(':', key_pos + pattern.size());
    if (colon_pos == std::string::npos) return "";
    size_t first_quote = json.find('\"', colon_pos + 1);
    if (first_quote == std::string::npos) return "";
    std::string result;
    for (size_t i = first_quote + 1; i < json.size(); ++i) {
      if (json[i] == '\\' && i + 1 < json.size()) {
        ++i;
        switch (json[i]) {
          case 'n': result.push_back('\n'); break;
          case 'r': result.push_back('\r'); break;
          case 't': result.push_back('\t'); break;
          default: result.push_back(json[i]); break;
        }
      } else if (json[i] == '\"') {
        break;
      } else {
        result.push_back(json[i]);
      }
    }
    return result;
  }

  inline bool extractJsonBoolField(const std::string& json, const std::string& key, bool default_val = false) {
    const std::string pattern = "\"" + key + "\"";
    size_t key_pos            = json.find(pattern);
    if (key_pos == std::string::npos) return default_val;
    size_t colon_pos = json.find(':', key_pos + pattern.size());
    if (colon_pos == std::string::npos) return default_val;
    size_t i = colon_pos + 1;
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t' || json[i] == '\n' || json[i] == '\r')) ++i;
    if (json.compare(i, 4, "true") == 0) return true;
    if (json.compare(i, 5, "false") == 0) return false;
    return default_val;
  }

  inline int extractJsonIntField(const std::string& json, const std::string& key, int default_val = 0) {
    const std::string pattern = "\"" + key + "\"";
    size_t key_pos            = json.find(pattern);
    if (key_pos == std::string::npos) return default_val;
    size_t colon_pos = json.find(':', key_pos + pattern.size());
    if (colon_pos == std::string::npos) return default_val;
    size_t i = colon_pos + 1;
    while (i < json.size() && (json[i] == ' ' || json[i] == '\t' || json[i] == '\n' || json[i] == '\r')) ++i;
    if (i >= json.size()) return default_val;
    char* end_ptr = nullptr;
    long val      = std::strtol(json.c_str() + i, &end_ptr, 10);
    if (end_ptr == json.c_str() + i) return default_val;
    return static_cast<int>(val);
  }

  inline std::vector<std::string> extractJsonStringArrayField(const std::string& json, const std::string& key) {
    std::vector<std::string> out;
    const std::string pattern = "\"" + key + "\"";
    size_t key_pos            = json.find(pattern);
    if (key_pos == std::string::npos) return out;
    size_t colon_pos = json.find(':', key_pos + pattern.size());
    if (colon_pos == std::string::npos) return out;
    size_t start_arr = json.find('[', colon_pos + 1);
    if (start_arr == std::string::npos) return out;

    size_t i = start_arr + 1;
    while (i < json.size()) {
      while (i < json.size() && (json[i] == ' ' || json[i] == ',' || json[i] == '\t' || json[i] == '\n' || json[i] == '\r')) ++i;
      if (i >= json.size() || json[i] == ']') break;
      if (json[i] != '\"') {
        ++i;
        continue;
      }
      ++i; // skip opening quote
      std::string item;
      while (i < json.size() && json[i] != '\"') {
        if (json[i] == '\\' && i + 1 < json.size()) {
          ++i;
          switch (json[i]) {
            case 'n': item.push_back('\n'); break;
            case 'r': item.push_back('\r'); break;
            case 't': item.push_back('\t'); break;
            default: item.push_back(json[i]); break;
          }
        } else {
          item.push_back(json[i]);
        }
        ++i;
      }
      if (i < json.size() && json[i] == '\"') ++i;
      out.push_back(std::move(item));
    }
    return out;
  }

  inline std::vector<uint8_t> packPointCloudFrame(WebBinaryType type, const float* xyz_data, uint32_t point_count) {
    const size_t payload_bytes = static_cast<size_t>(point_count) * 3 * sizeof(float);
    std::vector<uint8_t> buf(8 + payload_bytes, 0);
    buf[0] = static_cast<uint8_t>(type);
    std::memcpy(buf.data() + 4, &point_count, sizeof(uint32_t));
    if (payload_bytes > 0 && xyz_data != nullptr) {
      std::memcpy(buf.data() + 8, xyz_data, payload_bytes);
    }
    return buf;
  }

  inline std::vector<uint8_t> packGridMapFrame(uint32_t width, uint32_t height, float resolution, float origin_x, float origin_y, float origin_z,
                                               const int8_t* data, size_t data_size) {
    std::vector<uint8_t> buf(28 + data_size, 0);
    buf[0] = static_cast<uint8_t>(WebBinaryType::GRID_MAP);
    std::memcpy(buf.data() + 4, &width, sizeof(uint32_t));
    std::memcpy(buf.data() + 8, &height, sizeof(uint32_t));
    std::memcpy(buf.data() + 12, &resolution, sizeof(float));
    std::memcpy(buf.data() + 16, &origin_x, sizeof(float));
    std::memcpy(buf.data() + 20, &origin_y, sizeof(float));
    std::memcpy(buf.data() + 24, &origin_z, sizeof(float));
    if (data_size > 0 && data != nullptr) {
      std::memcpy(buf.data() + 28, data, data_size);
    }
    return buf;
  }

  struct web_http_response_t {
    unsigned int status = 200;
    std::string content_type = "application/octet-stream";
    std::string body;
    std::vector<std::pair<std::string, std::string>> headers;
  };

  inline std::string urlDecode(const std::string& input) {
    std::string out;
    out.reserve(input.size());
    for (size_t i = 0; i < input.size(); ++i) {
      if (input[i] == '%' && i + 2 < input.size()) {
        auto hexVal = [](char c) -> int {
          if (c >= '0' && c <= '9') return c - '0';
          if (c >= 'a' && c <= 'f') return c - 'a' + 10;
          if (c >= 'A' && c <= 'F') return c - 'A' + 10;
          return -1;
        };
        int hi = hexVal(input[i + 1]);
        int lo = hexVal(input[i + 2]);
        if (hi >= 0 && lo >= 0) {
          out.push_back(static_cast<char>((hi << 4) | lo));
          i += 2;
          continue;
        }
      } else if (input[i] == '+') {
        out.push_back(' ');
        continue;
      }
      out.push_back(input[i]);
    }
    return out;
  }

  inline std::string extractUrlQueryParam(const std::string& query, const std::string& key) {
    size_t pos = 0;
    while (pos < query.size()) {
      size_t amp  = query.find('&', pos);
      std::string pair = (amp == std::string::npos) ? query.substr(pos) : query.substr(pos, amp - pos);
      size_t eq   = pair.find('=');
      std::string k = (eq == std::string::npos) ? pair : pair.substr(0, eq);
      if (urlDecode(k) == key) {
        return (eq == std::string::npos) ? "" : urlDecode(pair.substr(eq + 1));
      }
      if (amp == std::string::npos) break;
      pos = amp + 1;
    }
    return "";
  }

  class WebViewerServer {
  public:
    using ActionResponder = std::function<void(bool success, const std::string& message)>;
    using ActionHandler   = std::function<void(const std::string& raw_json, ActionResponder respond)>;
    using HttpGetHandler  = std::function<web_http_response_t(const std::string& query)>;
    using LogCallback     = std::function<void(const std::string& msg)>;

    explicit WebViewerServer(const web_server_config_t& config = web_server_config_t()) : cfg_(config) {}

    ~WebViewerServer() { stop(); }

    void setInfoLogger(LogCallback cb) { info_logger_ = std::move(cb); }
    void setWarnLogger(LogCallback cb) { warn_logger_ = std::move(cb); }

    void registerHttpGetHandler(const std::string& path, HttpGetHandler handler) {
      std::lock_guard<std::mutex> lock(state_mtx_);
      http_get_handlers_[path] = std::move(handler);
    }

    void registerAction(const web_action_def_t& def, ActionHandler handler) {
      std::lock_guard<std::mutex> lock(state_mtx_);
      auto it = std::find_if(action_defs_.begin(), action_defs_.end(), [&](const web_action_def_t& d) { return d.id == def.id; });
      if (it != action_defs_.end()) {
        *it = def;
      } else {
        action_defs_.push_back(def);
      }
      action_handlers_[def.id] = std::move(handler);
    }

    bool start() {
      if (running_.exchange(true)) {
        return true;
      }

      try {
        ioc_     = std::make_unique<net::io_context>(1);
        auto addr = net::ip::make_address(cfg_.host);
        tcp::endpoint ep(addr, cfg_.port);

        acceptor_ = std::make_unique<tcp::acceptor>(*ioc_);
        acceptor_->open(ep.protocol());
        acceptor_->set_option(net::socket_base::reuse_address(true));
        acceptor_->bind(ep);
        acceptor_->listen(net::socket_base::max_listen_connections);

        doAccept();

        server_thread_ = std::thread([this]() {
          try {
            ioc_->run();
          } catch (const std::exception& e) {
            if (warn_logger_) warn_logger_(std::string("WebViewerServer io_context error: ") + e.what());
          }
        });

        if (info_logger_) {
          info_logger_("WebViewerServer listening on http://" + cfg_.host + ":" + std::to_string(cfg_.port));
        }
        return true;
      } catch (const std::exception& e) {
        running_ = false;
        if (warn_logger_) {
          warn_logger_(std::string("Failed to start WebViewerServer: ") + e.what());
        }
        return false;
      }
    }

    void stop() {
      if (!running_.exchange(false)) {
        return;
      }
      if (ioc_) {
        net::post(*ioc_, [this]() {
          beast::error_code ec;
          if (acceptor_) acceptor_->close(ec);
          for (auto& session : sessions_) {
            session->close();
          }
          sessions_.clear();
          ioc_->stop();
        });
      }
      if (server_thread_.joinable()) {
        server_thread_.join();
      }
      acceptor_.reset();
      ioc_.reset();
    }

    void updateBinaryLayer(WebBinaryType type, std::vector<uint8_t> frame) {
      auto shared_frame = std::make_shared<std::vector<uint8_t>>(std::move(frame));
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        latest_binary_[static_cast<uint8_t>(type)] = shared_frame;
      }
      broadcastBinary(shared_frame, static_cast<uint8_t>(type));
    }

    void updatePoseJson(const std::string& pose_json) {
      auto shared_text = std::make_shared<std::string>(pose_json);
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        latest_pose_json_ = shared_text;
      }
      broadcastText(shared_text, 0xF0);
    }

    void updateSystemStateJson(const std::string& sys_json) {
      auto shared_text = std::make_shared<std::string>(sys_json);
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        latest_system_state_json_ = shared_text;
      }
      broadcastText(shared_text, 0xF1);
    }

    void updateDiagnosticsJson(const std::string& diag_json) {
      auto shared_text = std::make_shared<std::string>(diag_json);
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        latest_diagnostics_json_ = shared_text;
      }
      broadcastText(shared_text, 0xF2);
    }

    void pushLog(const web_log_entry_t& entry) {
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        log_buffer_.push_back(entry);
        if (log_buffer_.size() > cfg_.max_log_buffer) {
          log_buffer_.pop_front();
        }
      }
      std::string json = "{\"type\":\"log\",\"level\":\"" + escapeJsonString(entry.level) + "\",\"node\":\"" + escapeJsonString(entry.node) +
                         "\",\"msg\":\"" + escapeJsonString(entry.msg) + "\"}";
      broadcastText(std::make_shared<std::string>(std::move(json)), 0);
    }

    void clearVisualState() {
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        latest_binary_.clear();
        latest_pose_json_.reset();
        log_buffer_.clear();
      }
      broadcastText(std::make_shared<std::string>("{\"type\":\"viewer_reset\"}"), 0);
    }

    void broadcastJson(const std::string& json) { broadcastText(std::make_shared<std::string>(json), 0); }

    size_t clientCount() const { return client_count_.load(); }

  private:
    struct OutboundMsg {
      bool is_binary          = false;
      uint8_t coalesce_key    = 0; // non-zero -> replace existing queued frame with same key
      std::shared_ptr<std::vector<uint8_t>> binary_data;
      std::shared_ptr<std::string> text_data;
    };

    class WsSession : public std::enable_shared_from_this<WsSession> {
    public:
      WsSession(tcp::socket&& socket, WebViewerServer& server) : ws_(std::move(socket)), server_(server) {}

      void accept(http::request<http::string_body> req) {
        ws_.set_option(websocket::stream_base::timeout::suggested(beast::role_type::server));
        ws_.set_option(websocket::stream_base::decorator([](websocket::response_type& res) { res.set(http::field::server, "simple_slam-web-viewer"); }));
        ws_.async_accept(req, beast::bind_front_handler(&WsSession::onAccept, shared_from_this()));
      }

      void enqueue(OutboundMsg msg) {
        net::post(ws_.get_executor(), [self = shared_from_this(), m = std::move(msg)]() mutable { self->enqueueImpl(std::move(m)); });
      }

      void close() {
        net::post(ws_.get_executor(), [self = shared_from_this()]() { self->ws_.next_layer().close(); });
      }

    private:
      websocket::stream<beast::tcp_stream> ws_;
      WebViewerServer& server_;
      beast::flat_buffer read_buffer_;
      std::deque<OutboundMsg> write_queue_;
      bool writing_ = false;

      void onAccept(beast::error_code ec) {
        if (ec) return;
        server_.addSession(shared_from_this());
        server_.sendInitialSnapshot(shared_from_this());
        doRead();
      }

      void doRead() {
        ws_.async_read(read_buffer_, beast::bind_front_handler(&WsSession::onRead, shared_from_this()));
      }

      void onRead(beast::error_code ec, std::size_t /*bytes_transferred*/) {
        if (ec) {
          server_.removeSession(shared_from_this());
          return;
        }
        std::string payload = beast::buffers_to_string(read_buffer_.data());
        read_buffer_.consume(read_buffer_.size());
        server_.handleClientMessage(shared_from_this(), payload);
        doRead();
      }

      void enqueueImpl(OutboundMsg msg) {
        // Coalesce replaceable messages (like repeated point clouds or poses) so slow clients stay real-time
        if (msg.coalesce_key != 0) {
          size_t start_idx = writing_ ? 1 : 0;
          for (size_t i = start_idx; i < write_queue_.size(); ++i) {
            if (write_queue_[i].coalesce_key == msg.coalesce_key) {
              write_queue_[i] = std::move(msg);
              return;
            }
          }
        }
        constexpr size_t kMaxQueueSize = 64;
        if (write_queue_.size() >= kMaxQueueSize) {
          if (writing_ && write_queue_.size() > 1) {
            write_queue_.erase(write_queue_.begin() + 1);
          } else if (!writing_) {
            write_queue_.pop_front();
          }
        }
        write_queue_.push_back(std::move(msg));
        if (!writing_) {
          doWrite();
        }
      }

      void doWrite() {
        if (write_queue_.empty()) {
          writing_ = false;
          return;
        }
        writing_        = true;
        const auto& top = write_queue_.front();
        ws_.binary(top.is_binary);
        if (top.is_binary) {
          ws_.async_write(net::buffer(*top.binary_data), beast::bind_front_handler(&WsSession::onWrite, shared_from_this()));
        } else {
          ws_.async_write(net::buffer(*top.text_data), beast::bind_front_handler(&WsSession::onWrite, shared_from_this()));
        }
      }

      void onWrite(beast::error_code ec, std::size_t /*bytes_transferred*/) {
        if (ec) {
          server_.removeSession(shared_from_this());
          return;
        }
        write_queue_.pop_front();
        doWrite();
      }
    };

    class HttpSession : public std::enable_shared_from_this<HttpSession> {
    public:
      HttpSession(tcp::socket&& socket, WebViewerServer& server) : stream_(std::move(socket)), server_(server) {}

      void start() { doRead(); }

    private:
      beast::tcp_stream stream_;
      WebViewerServer& server_;
      beast::flat_buffer buffer_;
      http::request<http::string_body> req_;

      void doRead() {
        req_ = {};
        stream_.expires_after(std::chrono::seconds(30));
        http::async_read(stream_, buffer_, req_, beast::bind_front_handler(&HttpSession::onRead, shared_from_this()));
      }

      void onRead(beast::error_code ec, std::size_t /*bytes_transferred*/) {
        if (ec == http::error::end_of_stream || ec) {
          beast::error_code close_ec;
          stream_.socket().shutdown(tcp::socket::shutdown_send, close_ec);
          return;
        }

        if (websocket::is_upgrade(req_)) {
          std::make_shared<WsSession>(stream_.release_socket(), server_)->accept(std::move(req_));
          return;
        }

        handleHttpRequest();
      }

      static std::string mimeType(const std::string& path) {
        auto dot = path.rfind('.');
        if (dot == std::string::npos) return "application/octet-stream";
        std::string ext = path.substr(dot);
        if (ext == ".html" || ext == ".htm") return "text/html; charset=utf-8";
        if (ext == ".js" || ext == ".mjs") return "application/javascript; charset=utf-8";
        if (ext == ".css") return "text/css; charset=utf-8";
        if (ext == ".json") return "application/json; charset=utf-8";
        if (ext == ".svg") return "image/svg+xml";
        if (ext == ".png") return "image/png";
        if (ext == ".ico") return "image/x-icon";
        return "application/octet-stream";
      }

      void handleHttpRequest() {
        auto res = std::make_shared<http::response<http::string_body>>();
        res->version(req_.version());
        res->keep_alive(req_.keep_alive());
        res->set(http::field::server, "simple_slam-web-viewer");
        res->set(http::field::cache_control, "no-cache");

        std::string target = std::string(req_.target());
        std::string query;
        auto qpos = target.find('?');
        if (qpos != std::string::npos) {
          query  = target.substr(qpos + 1);
          target = target.substr(0, qpos);
        }

        if (req_.method() != http::verb::get && req_.method() != http::verb::head) {
          res->result(http::status::method_not_allowed);
          res->set(http::field::content_type, "text/plain");
          res->body() = "Method not allowed";
          res->prepare_payload();
          writeResponse(res);
          return;
        }

        if (target == "/api/health") {
          res->result(http::status::ok);
          res->set(http::field::content_type, "application/json");
          res->set(http::field::access_control_allow_origin, "*");
          res->body() = "{\"status\":\"ok\",\"app\":\"" + escapeJsonString(server_.cfg_.app_name) + "\",\"port\":" +
                        std::to_string(server_.cfg_.port) + ",\"clients\":" + std::to_string(server_.clientCount()) + "}";
          res->prepare_payload();
          writeResponse(res);
          return;
        }

        HttpGetHandler custom_handler = server_.findHttpGetHandler(target);
        if (custom_handler) {
          try {
            web_http_response_t hr = custom_handler(query);
            res->result(static_cast<http::status>(hr.status));
            res->set(http::field::content_type, hr.content_type);
            for (const auto& h : hr.headers) {
              res->set(h.first, h.second);
            }
            if (req_.method() == http::verb::get) {
              res->body() = std::move(hr.body);
            }
          } catch (const std::exception& e) {
            res->result(http::status::internal_server_error);
            res->set(http::field::content_type, "text/plain");
            res->body() = std::string("Handler error: ") + e.what();
          }
          res->prepare_payload();
          writeResponse(res);
          return;
        }

        if (target.empty() || target == "/") {
          target = "/index.html";
        }

        if (target.find("..") != std::string::npos || target[0] != '/') {
          res->result(http::status::bad_request);
          res->set(http::field::content_type, "text/plain");
          res->body() = "Bad request";
          res->prepare_payload();
          writeResponse(res);
          return;
        }

        std::filesystem::path full_path = std::filesystem::path(server_.cfg_.web_root) / target.substr(1);
        std::ifstream ifs(full_path, std::ios::binary);
        if (!ifs) {
          res->result(http::status::not_found);
          res->set(http::field::content_type, "text/plain");
          res->body() = "Not found: " + target;
          res->prepare_payload();
          writeResponse(res);
          return;
        }

        std::ostringstream ss;
        ss << ifs.rdbuf();
        res->result(http::status::ok);
        res->set(http::field::content_type, mimeType(full_path.string()));
        if (req_.method() == http::verb::get) {
          res->body() = ss.str();
        }
        res->prepare_payload();
        writeResponse(res);
      }

      void writeResponse(std::shared_ptr<http::response<http::string_body>> res) {
        auto self = shared_from_this();
        http::async_write(stream_, *res, [self, res](beast::error_code ec, std::size_t /*bytes*/) {
          if (ec || !res->keep_alive()) {
            beast::error_code close_ec;
            self->stream_.socket().shutdown(tcp::socket::shutdown_send, close_ec);
            return;
          }
          self->doRead();
        });
      }
    };

    web_server_config_t cfg_;
    std::unique_ptr<net::io_context> ioc_;
    std::unique_ptr<tcp::acceptor> acceptor_;
    std::thread server_thread_;
    std::atomic<bool> running_{false};
    std::atomic<size_t> client_count_{0};

    std::set<std::shared_ptr<WsSession>> sessions_;

    mutable std::mutex state_mtx_;
    std::unordered_map<uint8_t, std::shared_ptr<std::vector<uint8_t>>> latest_binary_;
    std::shared_ptr<std::string> latest_pose_json_;
    std::shared_ptr<std::string> latest_system_state_json_;
    std::shared_ptr<std::string> latest_diagnostics_json_;
    std::deque<web_log_entry_t> log_buffer_;
    std::vector<web_action_def_t> action_defs_;
    std::unordered_map<std::string, ActionHandler> action_handlers_;
    std::unordered_map<std::string, HttpGetHandler> http_get_handlers_;

    LogCallback info_logger_;
    LogCallback warn_logger_;

    HttpGetHandler findHttpGetHandler(const std::string& path) const {
      std::lock_guard<std::mutex> lock(state_mtx_);
      auto it = http_get_handlers_.find(path);
      return (it != http_get_handlers_.end()) ? it->second : HttpGetHandler{};
    }

    void doAccept() {
      acceptor_->async_accept(net::make_strand(*ioc_), [this](beast::error_code ec, tcp::socket socket) {
        if (!ec && running_) {
          std::make_shared<HttpSession>(std::move(socket), *this)->start();
        }
        if (running_) {
          doAccept();
        }
      });
    }

    void addSession(std::shared_ptr<WsSession> session) {
      net::post(*ioc_, [this, s = std::move(session)]() {
        sessions_.insert(s);
        client_count_.store(sessions_.size());
      });
    }

    void removeSession(std::shared_ptr<WsSession> session) {
      net::post(*ioc_, [this, s = std::move(session)]() {
        sessions_.erase(s);
        client_count_.store(sessions_.size());
      });
    }

    void broadcastBinary(std::shared_ptr<std::vector<uint8_t>> data, uint8_t coalesce_key) {
      if (!running_ || !ioc_) return;
      net::post(*ioc_, [this, d = std::move(data), key = coalesce_key]() {
        for (const auto& s : sessions_) {
          OutboundMsg msg;
          msg.is_binary    = true;
          msg.coalesce_key = key;
          msg.binary_data  = d;
          s->enqueue(std::move(msg));
        }
      });
    }

    void broadcastText(std::shared_ptr<std::string> text, uint8_t coalesce_key) {
      if (!running_ || !ioc_) return;
      net::post(*ioc_, [this, t = std::move(text), key = coalesce_key]() {
        for (const auto& s : sessions_) {
          OutboundMsg msg;
          msg.is_binary    = false;
          msg.coalesce_key = key;
          msg.text_data    = t;
          s->enqueue(std::move(msg));
        }
      });
    }

    void sendInitialSnapshot(std::shared_ptr<WsSession> session) {
      std::string actions_json;
      std::string logs_json;
      std::shared_ptr<std::string> pose_json;
      std::shared_ptr<std::string> system_state_json;
      std::shared_ptr<std::string> diagnostics_json;
      std::vector<std::pair<uint8_t, std::shared_ptr<std::vector<uint8_t>>>> binary_layers;

      {
        std::lock_guard<std::mutex> lock(state_mtx_);

        std::ostringstream act;
        act << "{\"type\":\"actions\",\"actions\":[";
        for (size_t i = 0; i < action_defs_.size(); ++i) {
          if (i > 0) act << ",";
          const auto& a = action_defs_[i];
          act << "{\"id\":\"" << escapeJsonString(a.id) << "\",\"label\":\"" << escapeJsonString(a.label) << "\",\"style\":\""
              << escapeJsonString(a.style) << "\",\"group\":\"" << escapeJsonString(a.group) << "\"}";
        }
        act << "]}";
        actions_json = act.str();

        std::ostringstream lg;
        lg << "{\"type\":\"log_history\",\"logs\":[";
        for (size_t i = 0; i < log_buffer_.size(); ++i) {
          if (i > 0) lg << ",";
          const auto& e = log_buffer_[i];
          lg << "{\"level\":\"" << escapeJsonString(e.level) << "\",\"node\":\"" << escapeJsonString(e.node) << "\",\"msg\":\""
             << escapeJsonString(e.msg) << "\"}";
        }
        lg << "]}";
        logs_json = lg.str();

        pose_json         = latest_pose_json_;
        system_state_json = latest_system_state_json_;
        diagnostics_json  = latest_diagnostics_json_;
        for (const auto& kv : latest_binary_) {
          binary_layers.emplace_back(kv.first, kv.second);
        }
      }

      {
        OutboundMsg m;
        m.is_binary = false;
        m.text_data = std::make_shared<std::string>(std::move(actions_json));
        session->enqueue(std::move(m));
      }
      if (system_state_json) {
        OutboundMsg m;
        m.is_binary    = false;
        m.coalesce_key = 0xF1;
        m.text_data    = system_state_json;
        session->enqueue(std::move(m));
      }
      if (diagnostics_json) {
        OutboundMsg m;
        m.is_binary    = false;
        m.coalesce_key = 0xF2;
        m.text_data    = diagnostics_json;
        session->enqueue(std::move(m));
      }
      {
        OutboundMsg m;
        m.is_binary = false;
        m.text_data = std::make_shared<std::string>(std::move(logs_json));
        session->enqueue(std::move(m));
      }
      if (pose_json) {
        OutboundMsg m;
        m.is_binary    = false;
        m.coalesce_key = 0xF0;
        m.text_data    = pose_json;
        session->enqueue(std::move(m));
      }
      for (const auto& kv : binary_layers) {
        OutboundMsg m;
        m.is_binary    = true;
        m.coalesce_key = kv.first;
        m.binary_data  = kv.second;
        session->enqueue(std::move(m));
      }
    }

    void handleClientMessage(std::shared_ptr<WsSession> session, const std::string& raw_json) {
      std::string type = extractJsonStringField(raw_json, "type");
      if (type != "action") return;

      std::string action_id = extractJsonStringField(raw_json, "id");
      if (action_id.empty()) {
        action_id = extractJsonStringField(raw_json, "name");
      }

      ActionHandler handler;
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        auto it = action_handlers_.find(action_id);
        if (it != action_handlers_.end()) {
          handler = it->second;
        }
      }

      auto respond = [session, action_id](bool success, const std::string& message) {
        std::string res_json = "{\"type\":\"action_result\",\"id\":\"" + escapeJsonString(action_id) + "\",\"success\":" +
                               (success ? "true" : "false") + ",\"message\":\"" + escapeJsonString(message) + "\"}";
        OutboundMsg m;
        m.is_binary = false;
        m.text_data = std::make_shared<std::string>(std::move(res_json));
        session->enqueue(std::move(m));
      };

      if (!handler) {
        respond(false, "Unknown action: " + action_id);
        return;
      }

      try {
        handler(raw_json, respond);
      } catch (const std::exception& e) {
        respond(false, std::string("Action exception: ") + e.what());
      }
    }
  };

} // namespace simple_slam
