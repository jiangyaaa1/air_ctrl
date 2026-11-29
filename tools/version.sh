#!/usr/bin/env bash
# Save named checkpoints; recover onto a new branch without erasing history.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd -- "$project_dir"

usage() {
    cat <<'HELP'
用法：bash tools/version.sh <操作> [说明或版本]
  init                初始化本地仓库并保存第一个阶段
  save "阶段说明"     保存源码和工程参数，生成 checkpoint-* 标签
  list                查看所有已保存阶段
  restore <标签/提交> 在新分支恢复该阶段；有未保存修改时拒绝操作
  push                上传当前分支和阶段标签到已配置的 origin
HELP
}

require_repo() {
    if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
        echo '请先运行：bash tools/version.sh init' >&2
        exit 1
    fi
}

save_checkpoint() {
    local message="$1" checkpoint
    git add -A
    if ! git rev-parse --verify HEAD >/dev/null 2>&1 || ! git diff --cached --quiet; then
        git commit -m "$message"
    fi
    checkpoint="checkpoint-$(date -u +%Y%m%dT%H%M%SZ)-$(git rev-parse --short HEAD)"
    if ! git show-ref --verify --quiet "refs/tags/$checkpoint"; then
        git tag -a "$checkpoint" -m "$message"
    fi
    echo "本地阶段已保存：$checkpoint"
    echo '上传 GitHub：bash tools/version.sh push'
}

case "${1:-help}" in
    init)
        if ! git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
            git init -b main
        fi
        save_checkpoint '初始阶段：保存当前 air_ctrl 源码和工程参数（未经飞行验证）'
        ;;
    save)
        require_repo
        if [[ -z "${2:-}" ]]; then
            echo '请填写阶段说明，例如：bash tools/version.sh save "修复起飞判断，地面测试通过"' >&2
            exit 1
        fi
        save_checkpoint "$2"
        ;;
    list)
        require_repo
        git log --all --decorate --oneline -30
        git tag --list 'checkpoint-*' --sort=-creatordate --format='%(refname:short)  %(contents:subject)'
        ;;
    restore)
        require_repo
        [[ -n "${2:-}" ]] || { usage; exit 1; }
        if [[ -n "$(git status --porcelain)" ]]; then
            echo '当前有未保存修改，请先用 save 保存，再恢复。' >&2
            exit 1
        fi
        target_commit="$(git rev-parse --verify --end-of-options "${2}^{commit}")"
        recovery_branch="restore/$(date -u +%Y%m%dT%H%M%SZ)-${target_commit:0:8}"
        git switch -c "$recovery_branch" "$target_commit"
        echo "已在新分支恢复：$recovery_branch；原分支及历史仍保留。"
        echo '重新编译后使用；此操作不会恢复设备上的固件或参数。'
        ;;
    push)
        require_repo
        if ! git remote get-url origin >/dev/null 2>&1; then
            echo '尚未配置 GitHub 远程仓库 origin；本地已保存的阶段不受影响。' >&2
            echo '请先在 GitHub 创建 air_ctrl 空仓库，然后执行：' >&2
            echo '  git remote add origin https://github.com/jiangyaaa1/air_ctrl.git' >&2
            echo '  bash tools/version.sh push' >&2
            exit 1
        fi
        git push -u origin HEAD
        git push origin 'refs/tags/checkpoint-*:refs/tags/checkpoint-*'
        echo '当前分支和阶段标签已上传 GitHub。'
        ;;
    help|-h|--help) usage ;;
    *) usage; exit 1 ;;
esac
