#include "musubi/core/nlp_node.hpp"
#include <curl/curl.h>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

namespace musubi {

static size_t write_cb(char *ptr, size_t size, size_t nmemb, void *userdata) {
  auto *buf = reinterpret_cast<std::string *>(userdata);
  buf->append(ptr, size * nmemb);
  return size * nmemb;
}

NlpNode::NlpNode(const rclcpp::NodeOptions &options)
    : Node("musubi_nlp", options) {
  this->declare_parameter("server_url", "http://127.0.0.1:8080");
  server_url_ = this->get_parameter("server_url").as_string();

  system_prompt_ =
      "You are MUSUBI, an on-device ROS2 robot assistant. "
      "Convert natural language commands into executable ROS2 task plans. "
      "Output valid JSON only. No explanation.";

  sub_ = this->create_subscription<std_msgs::msg::String>(
      "/musubi/query", 10,
      std::bind(&NlpNode::on_query, this, std::placeholders::_1));

  pub_ = this->create_publisher<std_msgs::msg::String>("/musubi/response", 10);

  RCLCPP_INFO(this->get_logger(), "MUSUBI NLP node started. server=%s",
              server_url_.c_str());
}

void NlpNode::on_query(const std_msgs::msg::String::SharedPtr msg) {
  RCLCPP_INFO(this->get_logger(), "Query: %s", msg->data.c_str());
  std::string raw = call_llama_server(msg->data);
  std::string content = extract_content(raw);
  RCLCPP_INFO(this->get_logger(), "Response: %s", content.c_str());
  auto out = std_msgs::msg::String();
  out.data = content;
  pub_->publish(out);
}

std::string NlpNode::call_llama_server(const std::string &user_input) {
  std::string url = server_url_ + "/v1/chat/completions";

  json req = {{"messages",
               json::array({{{"role", "system"}, {"content", system_prompt_}},
                            {{"role", "user"}, {"content", user_input}}})},
              {"max_tokens", 256},
              {"temperature", 0.0}};
  std::string body = req.dump();

  CURL *curl = curl_easy_init();
  if (!curl) {
    RCLCPP_ERROR(this->get_logger(), "curl_easy_init failed");
    return "";
  }

  std::string response_buf;
  struct curl_slist *headers = nullptr;
  headers = curl_slist_append(headers, "Content-Type: application/json");

  curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
  curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
  curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body.c_str());
  curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_cb);
  curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response_buf);
  curl_easy_setopt(curl, CURLOPT_TIMEOUT, 30L);

  CURLcode res = curl_easy_perform(curl);
  if (res != CURLE_OK) {
    RCLCPP_ERROR(this->get_logger(), "curl error: %s", curl_easy_strerror(res));
  }

  curl_slist_free_all(headers);
  curl_easy_cleanup(curl);
  return response_buf;
}

std::string NlpNode::extract_content(const std::string &json_response) {
  if (json_response.empty())
    return "{\"error\": \"no response\"}";
  try {
    json j = json::parse(json_response);
    return j["choices"][0]["message"]["content"].get<std::string>();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(this->get_logger(), "JSON parse error: %s", e.what());
    return "{\"error\": \"parse failed\"}";
  }
}

} // namespace musubi