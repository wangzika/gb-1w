# 当前代码拉取地址

本文档根据当前目录 `D:\github\softcode\01_sourcecode` 下已有代码仓库生成，用于记录每个项目的官方仓库网址和拉取命令。

## 仓库列表

| 本地目录 | 官方仓库网址 | 当前分支 | SSH 拉取地址 | HTTPS 拉取地址 |
| --- | --- | --- | --- | --- |
| `Livox-SDK2` | https://github.com/Livox-SDK/Livox-SDK2 | `master` | `git@github.com:Livox-SDK/Livox-SDK2.git` | `https://github.com/Livox-SDK/Livox-SDK2.git` |
| `livox_ros2_driver` | https://github.com/Livox-SDK/livox_ros2_driver | `master` | `git@github.com:Livox-SDK/livox_ros2_driver.git` | `https://github.com/Livox-SDK/livox_ros2_driver.git` |
| `genisom_l1_sdk` | https://github.com/zsibot/genisom_l1_sdk | `main` | `git@github.com:zsibot/genisom_l1_sdk.git` | `https://github.com/zsibot/genisom_l1_sdk.git` |
| `genisom_model` | https://github.com/zsibot/genisom_model | `main` | `git@github.com:zsibot/genisom_model.git` | `https://github.com/zsibot/genisom_model.git` |
| `genisom_vln` | https://github.com/zsibot/genisom_vln | `main` | `git@github.com:zsibot/genisom_vln.git` | `https://github.com/zsibot/genisom_vln.git` |

## 一键拉取全部代码

如果本机已经配置 GitHub SSH key，推荐使用 SSH：

```bash
git clone git@github.com:Livox-SDK/Livox-SDK2.git
git clone git@github.com:Livox-SDK/livox_ros2_driver.git
git clone git@github.com:zsibot/genisom_l1_sdk.git
git clone git@github.com:zsibot/genisom_model.git
git clone git@github.com:zsibot/genisom_vln.git
```

如果没有配置 SSH key，可以使用 HTTPS：

```bash
git clone https://github.com/Livox-SDK/Livox-SDK2.git
git clone https://github.com/Livox-SDK/livox_ros2_driver.git
git clone https://github.com/zsibot/genisom_l1_sdk.git
git clone https://github.com/zsibot/genisom_model.git
git clone https://github.com/zsibot/genisom_vln.git
```

## 进入目录后更新代码

```bash
cd Livox-SDK2
git pull

cd ../livox_ros2_driver
git pull

cd ../genisom_l1_sdk
git pull

cd ../genisom_model
git pull

cd ../genisom_vln
git pull
```

## GitHub 官方文档

- 克隆仓库官方文档：https://docs.github.com/zh/repositories/creating-and-managing-repositories/cloning-a-repository
- 配置 SSH 连接 GitHub：https://docs.github.com/zh/authentication/connecting-to-github-with-ssh
- Git clone 官方文档：https://git-scm.com/docs/git-clone
- Git pull 官方文档：https://git-scm.com/docs/git-pull
