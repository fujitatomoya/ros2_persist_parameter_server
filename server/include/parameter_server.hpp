// Copyright 2019 Sony Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PARAMETER_SERVER_HPP_
#define PARAMETER_SERVER_HPP_

#include <memory>
#include <string>
#include <sstream>
#include <atomic>
#include <set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"
#include "std_srvs/srv/trigger.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "yaml-cpp/yaml.h"

class ParameterServer : public rclcpp::Node
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(ParameterServer)

  ParameterServer(
    const std::string & node_name,
    const rclcpp::NodeOptions & options,
    const std::string & persistent_yaml_file);
  ~ParameterServer();

private:
#if RCLCPP_VERSION_MAJOR < 17
  std::shared_ptr<rclcpp::ParameterEventHandler> server_param_subscriber_;
  std::shared_ptr<rclcpp::ParameterCallbackHandle> storing_period_callback_handle_;
  std::shared_ptr<rclcpp::ParameterCallbackHandle> dynamic_typing_callback_handle_;
  std::shared_ptr<rclcpp::ParameterEventCallbackHandle> param_event_callback_handle_;
#endif
  // Server configuration parameters.
  // These are declared as regular node parameters (see DeclareServerParameters),
  // so that they can be inspected and reconfigured at runtime via the parameter API.
  bool must_save_on_update_ = false;
  bool allow_dynamic_typing_ = false;
  int64_t storing_period_ = 0;

  // Declare the server configuration parameters with descriptors,
  // unless they were already declared automatically from the parameter overrides.
  void DeclareServerParameters();

  // Declare a server configuration parameter if it is not declared yet, otherwise
  // read the already declared value. Returns the effective value either way.
  template<typename T>
  T DeclareOrGetServerParameter(
    const std::string & name,
    const T & default_value,
    const rcl_interfaces::msg::ParameterDescriptor & descriptor)
  {
    if (this->has_parameter(name)) {
      // automatically_declare_parameters_from_overrides already declared it
      return this->get_parameter(name).get_value<T>();
    }
    return this->declare_parameter<T>(name, default_value, descriptor);
  }
  // Using custom yaml file same as yaml format of ros2 parameter as much as possible,
  // so use rcl_yaml_param_parser functions directly to load custom persistent yaml file.
  void LoadYamlFile();

  // To store yaml into a file, think it's more convenient to use yaml_cpp than libyaml.
  // (rcl_yaml_param_parser/libyaml not contain store function)
  void StoreYamlFile();

  // To check whether yaml file is valid
  void CheckYamlFile();
  void CheckYamlFile(const std::string & file);
  void ValidateYamlFile(YAML::Node node, const std::string & key = "");
  void SaveNode(YAML::Emitter & out, YAML::Node node, const std::string & key = "");
  void updateStoringTimer(const rclcpp::Parameter & param);
  void updateDynamicTyping(const rclcpp::Parameter & param);
  rcl_interfaces::msg::SetParametersResult checkValidParams(
    const std::vector<rclcpp::Parameter> & parameters);


  // Check whether parameter name contains "persistent." in the parameter list
  bool CheckPersistentParam(const std::vector<rclcpp::Parameter> & parameters);

  // Check flag to store file
  std::atomic_bool param_update_;

  // True while the yaml file is loaded, to skip save-on-update meanwhile
  std::atomic_bool yaml_loading_{false};

  // yaml file to load/store
  std::string persistent_yaml_file_;

  // store changed(add, update) parameter name contains "persistent."
  // after checking in 'parameter_events' callback
  std::set<std::string> changed_parameter_lists_;

  // To adapt the original yaml format that contain namespace(optional) and nodename(can be /**)
  bool parameter_use_stars_ = false;
  bool parameter_ns_exist_ = false;
  bool parameter_name_exist_ = false;
  std::string node_name_;

  // set parameters callback handler
  OnSetParametersCallbackHandle::SharedPtr callback_handler_;
#if RCLCPP_VERSION_MAJOR >= 17
  // PostSetParametersCallback is available in Iron (rclcpp 17.x) and later
  PostSetParametersCallbackHandle::SharedPtr post_set_callback_handler_;
#endif

  // for periodic storing to the file system
  rclcpp::TimerBase::SharedPtr timer_;
  void TimerCallback();

  // For manual triggering of save
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_trigger_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_trigger_;
};

#endif  // PARAMETER_SERVER_HPP_
