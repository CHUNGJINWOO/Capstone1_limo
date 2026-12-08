import sys
out, bytes_, period = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
fc_list = fc_use = ''
if bytes_:
    fc_list = ('<flow_controller_descriptor_list><flow_controller_descriptor><name>depth_fc</name><scheduler>FIFO</scheduler>'
               '<max_bytes_per_period>%d</max_bytes_per_period><period_ms>%d</period_ms></flow_controller_descriptor></flow_controller_descriptor_list>' % (bytes_, period))
    fc_use = '<publishMode><kind>ASYNCHRONOUS</kind><flow_controller_name>depth_fc</flow_controller_name></publishMode>'
open(out, 'w').write('''<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type><maxMessageSize>1200</maxMessageSize></transport_descriptor></transport_descriptors>
  <participant profile_name="p" is_default_profile="true"><rtps><userTransports><transport_id>udp</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>%s</rtps></participant>
  <data_writer profile_name="dw_default" is_default_profile="true"><historyMemoryPolicy>DYNAMIC</historyMemoryPolicy></data_writer>
  <data_reader profile_name="dr_default" is_default_profile="true"><historyMemoryPolicy>DYNAMIC</historyMemoryPolicy></data_reader>
  <data_writer profile_name="/camera/depth/ldc"><historyMemoryPolicy>DYNAMIC</historyMemoryPolicy><qos><data_sharing><kind>OFF</kind></data_sharing>%s</qos></data_writer>
</profiles>''' % (fc_list, fc_use))
