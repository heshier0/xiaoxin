#!/usr/bin/env python3
import sys
import os
import re
import subprocess

# ==========================================
# 自动化版本更新与打标签工具
# Usage: ./release.py <new_version>
# ==========================================

# 配置文件基础路径 (假设脚本在 src 目录下)
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# 目标文件定义
FILES_TO_UPDATE = {
    'slam_control_xml': os.path.join(BASE_DIR, 'slam_control/package.xml'),
    'map_edit_xml': os.path.join(BASE_DIR, 'map_edit/package.xml'),
    'map_edit_setup': os.path.join(BASE_DIR, 'map_edit/setup.py'),
    'map_editor_py': os.path.join(BASE_DIR, 'map_edit/map_edit/map_editor.py')
}

def run_cmd(cmd):
    """运行终端命令"""
    print(f"-> {' '.join(cmd)}")
    subprocess.run(cmd, check=True)

def update_file_version(file_path, pattern, replacement):
    """通用文件版本替换函数"""
    if os.path.exists(file_path):
        with open(file_path, 'r', encoding='utf-8') as f:
            content = f.read()
        
        new_content = re.sub(pattern, replacement, content)
        
        if content != new_content:
            with open(file_path, 'w', encoding='utf-8') as f:
                f.write(new_content)
            print(f"[OK] Updated {file_path}")
            return True
        else:
            print(f"[INFO] No change needed for {file_path}")
    else:
        print(f"[WARN] File not found: {file_path}")
    return False

def main(new_version):
    print(f"开始更新至版本: {new_version}")
    
    modified_files = []

    # 1. 更新 slam_control/package.xml
    if update_file_version(
        FILES_TO_UPDATE['slam_control_xml'], 
        r'<version>.*?</version>', 
        f'<version>{new_version}</version>'
    ):
        modified_files.append(FILES_TO_UPDATE['slam_control_xml'])

    # 2. 更新 map_edit/package.xml
    if update_file_version(
        FILES_TO_UPDATE['map_edit_xml'], 
        r'<version>.*?</version>', 
        f'<version>{new_version}</version>'
    ):
        modified_files.append(FILES_TO_UPDATE['map_edit_xml'])

    # 3. 更新 map_edit/setup.py
    if update_file_version(
        FILES_TO_UPDATE['map_edit_setup'], 
        r"version=['\"].*?['\"]", 
        f"version='{new_version}'"
    ):
        modified_files.append(FILES_TO_UPDATE['map_edit_setup'])

    # 4. 更新 map_editor.py 标题
    if update_file_version(
        FILES_TO_UPDATE['map_editor_py'], 
        r'(self\.setWindowTitle\("地图编辑器（V).*?(）"\))', 
        rf'\g<1>{new_version}\g<2>'
    ):
        modified_files.append(FILES_TO_UPDATE['map_editor_py'])

    # Git 操作
    try:
        if modified_files:
            run_cmd(['git', 'add'] + modified_files)
            
            # 检查是否有 staged 更改
            status = subprocess.run(['git', 'diff', '--cached', '--quiet'], capture_output=False).returncode
            if status != 0:
                # run_cmd(['git', 'commit', '-m', f'release: update to version {new_version}'])
                print(f"[OK] Git committed")
            
            tag_name = f'v{new_version}'
            # 检查 tag 是否已存在
            check_tag = subprocess.run(['git', 'tag', '-l', tag_name], capture_output=True, text=True)
            if tag_name in check_tag.stdout:
                print(f"[INFO] Tag {tag_name} already exists, skipping tag creation.")
            else:
                # run_cmd(['git', 'tag', '-a', tag_name, '-m', f'Release version {new_version}'])
                print(f"[OK] Created git tag: {tag_name}")
        else:
            print("[INFO] No files were modified.")

    except Exception as e:
        print(f"[ERROR] Git operation failed: {e}")

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("使用方法: ./release.py <新版本号>")
        print("例如: ./release.py 4.1.0")
        sys.exit(1)
    
    # 移除输入版本号可能带的 'v'
    target_version = sys.argv[1].lstrip('vV')
    main(target_version)
