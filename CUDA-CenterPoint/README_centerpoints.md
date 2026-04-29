export LIBRARY_PATH=/data/install/TensorRT-8.5.3.1/lib:$LIBRARY_PATH
export LD_LIBRARY_PATH=/data/install/TensorRT-8.5.3.1/lib:$LD_LIBRARY_PATH
export CPLUS_INCLUDE_PATH=/data/install/TensorRT-8.5.3.1/include:$CPLUS_INCLUDE_PATH



cd  protobuf-3.6.1.2
./autogen.sh
./configure  --prefix=/usr/protobuf  # 为了与之前安装的protobuf版本分开来，设定配置目录
make
make check
sudo make install


./autogen.sh: 37: ./autogen.sh: autoreconf: not found
sudo apt-get install autoconf
sudo apt-get install automake
sudo apt-get install libtool



https://github.com/google/googletest/archive/release-1.8.1.zip
解压后放在你下载的protobuf源码根目录下third_party文件夹中，删除原来的googletest（第一次安编译没有，但是找到我这来的大部分都是编译失败的吧，再将googletest-release-1.8.1命名为googletest
gmock-1.7.0


./centerpoint: error while loading shared libraries: libprotobuf.so.17: cannot open shared object file: No such file or directory
1. 一般安装目录在：
/usr/local/lib
配置文件在：/etc/ld.so.conf文件中
将该目录加入到共享库的配置文件中

2. 将动态库文件加入配置：执行vi /etc/ld.so.conf，在"include ld.so.conf.d/*.conf"下方增加"/usr/local/lib"。

3. 保存后，在命令行终端执行：
/sbin/ldconfig -v
ldconfig



pip install terminaltables
pip install addict
pip install numba
pip install pycocotools



 File "onnx_export/export-scn.py", line 30, in <module>                                                                                                              
    import exptool                                                                                                                                                    
  File "/data/hc/CenterPoint/onnx_export/exptool.py", line 33, in <module>                                                                                            
    from tools.sparseconv_quantization import QuantAdd, SparseConvolutionQunat                                                                                        
ModuleNotFoundError: No module named 'tools.sparseconv_quantization' 

创建一个————init————.py文件





conv_w_OIK = conv_w_OIK * (bn_w * bn_var_rsqrt).reshape([-1] + [1] * (len(conv_w_OIK.shape) - 1))
RuntimeError: The size of tensor a (3) must match the size of tensor b (16) at non-singleton dimension 0

更新稀疏卷积等2版本




模型转化：
训练代码中：
1、python export_neck_head.py
2、export.sh




运行：
路径1： main.cpp   std::string Model_File = "../model/rpn_centerhead_sim.plan.123";
路径2：src/centerpoint.cpp scn_engine_ = spconv::load_engine_from_onnx("/data/1221.onnx");
./centerpoint ../data/test/ --verbose










