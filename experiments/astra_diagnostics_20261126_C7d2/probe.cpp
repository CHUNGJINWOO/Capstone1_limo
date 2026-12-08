#include <rclcpp/rclcpp.hpp>
#include <iostream>
int main(int argc,char **argv) {
 rclcpp::init(argc,argv);
 auto node=std::make_shared<rclcpp::Node>("param_probe");
 node->declare_parameter<int>("plain", 1);
 try {node->undeclare_parameter("plain"); std::cout<<"plain undeclare ok\n";} catch(const std::exception &e){std::cout<<"plain exception: "<<e.what()<<"\n";}
 auto handle=node->add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>& ps){rcl_interfaces::msg::SetParametersResult r; r.successful=true; for(const auto &p:ps) std::cout<<"callback "<<p.get_name()<<" type="<<p.get_type()<<"\n";return r;});
 node->declare_parameter<int>("with_callback", 1);
 try {node->undeclare_parameter("with_callback"); std::cout<<"callback undeclare ok\n";} catch(const std::exception &e){std::cout<<"callback exception: "<<e.what()<<"\n";}
 node->remove_on_set_parameters_callback(handle.get());
 rclcpp::shutdown();
}
