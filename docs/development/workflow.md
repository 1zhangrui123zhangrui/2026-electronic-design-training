# Workflow

当前推荐工作流为 `GitHub + CubeMX + CLion`。

## 开发路径

1. 在 GitHub 中管理分支、提交和协作。
2. 在 `projects/cubemx/competition_board_v1/` 中维护 `.ioc` 和生成工程。
3. 使用 CLion 打开工程并完成编译、调试和代码编写。
4. 将长期维护代码从生成目录抽离到 `application/`、`algorithms/`、`drivers/`、`hardware/`、`hal/`。

## 目录纪律

- 不新增当前不用的 IDE 工程入口目录。
- 不提交 IDE 本地状态垃圾文件。
- 不让 CubeMX 生成目录承担长期业务代码职责。
- 新建文件前先看根目录 `README.md` 中的落点规则。
