# 树莓派中角度测量代码

## 交叉编译环境配置
### 编译环境
可直接使用windows自带的wsl2虚拟机，其他Ubuntu等linux系统也可

推荐直接在树莓派中进行编译推荐直接在树莓派中进行编译

### 安装
编译需要`arm-linux-gnueabihf-gcc`
直接使用`apt`安装即可
```sh
sudo apt-get install gcc-arm-linux-gnueabihf
```
### 测试
```sh
arm-linux-gnueabihf-gcc -v
```

### WiringPi 配置
进入RAMS/lib目录，添加软连接
```sh
cd lib
ln -s libwiringPi.so.2.50 libwiringPi.so
```

## 编译代码
```sh
mkdir build
cd build
cmake ..
make
```


## 发送命令
55(帧头) 04(设备类型) 02(设备号) 01(功能指令)  00 AA(帧尾)
string 
55040201AA

## 返回命令
55(帧头) 04(设备类型) 02(设备号) 01(功能指令) 01(普通) 00 AA(帧尾)
55(帧头) 04(设备类型) 02(设备号) 01(功能指令) 02(高精度) 00 AA(帧尾)
