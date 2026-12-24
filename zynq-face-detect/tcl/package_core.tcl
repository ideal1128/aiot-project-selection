set here E:/ds_workplace/projects/zynq-face-detect/vivado
set repo [file join $here ip_repo]
file delete -force $repo
file mkdir $repo
read_verilog [file join $here cnn_accel_top_build.v]
synth_design -top cnn_accel_top -part xc7z020clg400-2 -mode out_of_context
ipx::package_project -root_dir $repo -vendor user -library ip -taxonomy /UserIP -import_files -force
load_features ipservices
set core [ipx::current_core]
set defs [list xilinx.com:interface:aximm_rtl:1.0 xilinx.com:interface:axis_rtl:1.0]
ipx::infer_bus_interfaces $defs $core
ipx::save_core $core
puts "CORE=[ipx::current_core]"
puts "PACK_OK"
