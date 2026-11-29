# 保存阶段与回退

本工程使用 Git 提交保存历史，用 `checkpoint-*` 标签标记阶段。只有已经保存的文件版本才能回退；创建仓库本身不会自动备份以后发生的修改。

## 首次初始化

在电脑本机终端进入工程目录后执行：

```bash
cd /home/jhh/code/stm32/air_ctrl
bash tools/version.sh init
```

如果提示 `.git` 为只读，需要在允许写入该目录的本机终端执行。当前受限会话不能修改 `.git`。

在 GitHub 账号 `jiangyaaa1` 下创建名为 `air_ctrl` 的空仓库（不要勾选自动生成 README、许可证和 .gitignore），随后连接并上传：

```bash
git remote add origin https://github.com/jiangyaaa1/air_ctrl.git
bash tools/version.sh push
```

如果 origin 已存在，先用 `git remote -v` 核对地址。GitHub 身份验证需要使用已有的 Git 凭据、SSH 或 GitHub CLI 登录；不要将访问令牌写入代码或远程地址。

## 每完成一个阶段

```bash
bash tools/version.sh save "填写这次改动和验证结果"
bash tools/version.sh push
```

建议在开始修改前、编译通过后、地面验证后、飞行验证后分别保存，并在说明中写明验证结果。初始快照仅代表保存时的代码，不代表已验证稳定。

## 查看与恢复

```bash
bash tools/version.sh list
bash tools/version.sh restore <上一步列出的标签或提交号>
```

恢复命令要求工作区没有未保存修改，然后创建 `restore/...` 新分支并切换到指定阶段，原分支和所有历史都会保留。若有修改，请先用 `save` 保存。恢复后可以继续修改、保存和上传该新分支。

回到主分支：

```bash
git switch main
```

## 保存范围

保存源码、STM32CubeMX 工程、构建配置、Web 页面及 `web/config.json`、`config/px4/` 参数文件。编译产物、日志、已有备份目录和本机凭据不上传。

回退只改变受版本管理的文件，不会自动更新 STM32 已烧录固件、PX4 当前参数、SD 卡内容或 MaixCAM 程序；需要重新编译，并按实际需要另行更新设备。
