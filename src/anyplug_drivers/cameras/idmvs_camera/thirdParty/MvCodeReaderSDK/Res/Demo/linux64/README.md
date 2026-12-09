# MvCodeReader SDK Demo（linux64）

针对跨平台的编译命令：

如：linux64/GrabImage：GrabImage.c (请在 `../linux64/GrabImage` 路径下输入以下命令)

- 编译命令：`make`（如果当前用户为 root 权限）/ `sudo make`（如果当前用户为非 root 权限）
- 运行命令：`./GrabImage`

如：linux64/Grab_Callback：Grab_ImageCallBack.c (请在 `../linux64/Grab_Callback` 路径下输入以下命令)

- 编译命令：`make`（如果当前用户为 root 权限）/ `sudo make`（如果当前用户为非 root 权限）
- 运行命令：`./Grab_ImageCallBack`

注意：编译运行前，需拷贝对应平台的 `xx.so` 文件至当前执行 demo 的路径下。

其余平台的示例 demo 编译与执行与以上操作一样，请参考。

---

For cross-platform compilation commands:

For example: linux64/GrabImage: grabImage.c (please in `../linux64/GrabImage` enter the following command)

- compile command: `make` (if the current user has root permission) / `sudo make` (if the current user has non-root permission)
- run command: `./GrabImage`

For example: linux64/Grab_Callback: Grab_ImageCallBack.c (please in `../linux64/Grab_Callback` enter the following command)

- compile command: `make` (if the current user has root permission) / `sudo make` (if the current user has non-root permission)
- run command: `./Grab_ImageCallBack`

Note: Before compiling and running, copy Include directory and all the `xx.so` files of the corresponding platform to the path where demo is currently executed.

Tips: For the rest of the platforms, compile and perform the sample demo as above.
