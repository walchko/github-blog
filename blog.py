#!/usr/bin/env python3
# -*- coding: utf-8 -*-
##############################################
# The MIT License (MIT)
# Copyright (c) 2014 Kevin Walchko
# see LICENSE for full details
##############################################
import html         # html stuff
import argparse     # get inputs
import os           # os.chdir
import subprocess   # run command line
import tempfile     # temp output file location
import shutil       # move and delete files/folders
import time         # timestamp in git push
import string       # filter hiden unicode
import sys          # exit
import pathlib      # path stuff
import math         # file sizes

try:
    import mistune      # markdown -> html
except:
    print("pip install -U mistune")
    sys.exit(-1)

################################################################

def run(cmd):
    """Runs a command string and returns the output"""
    cmds = cmd.split()
    return subprocess.check_output(cmds).strip().decode("utf-8")


def mkdir(path):
    """Makes a directory"""
    try:
        os.mkdir(path)
    except FileExistsError:
        # folder was already created ... it's ok
        pass


def rmdir(path):
    """Removes (deletes) a directory"""
    try:
        shutil.rmtree(path)
    except FileNotFoundError:
        # folder was already deleted or doesn't exist ... it's ok
        pass

def rm(fname):
    """Removes (deletes) a file or list of files"""
    if fname is None:
        # print(f"{Fore.RED}*** No file to remove ***{Fore.RESET}")
        raise Exception("No file name given")
        return
    if not isinstance(fname, list):
        fname = [fname]
    for f in fname:
        try:
            os.remove(f)
            # print(f"{Fore.RED}- {f}{Fore.RESET}")
        except FileNotFoundError:
            # folder was already deleted or doesn't exist ... it's ok
            pass


def find(path, fname):
    """
    Given a path, this will recursively search for a file (bob.txt) or
    pattern (*.txt). It returns an array of found file paths.
    """
    fn = []
    for p in pathlib.Path(path).rglob(fname):
        fn.append(p)
    return fn


def touch(file):
    """Given a file name, operates like the Unix touch command"""
    pathlib.Path(file).touch()


def file_size(s):
    """Given a file size in bytes, this returns a printable size

    Returns: (size, prefix) - > (12.345, 'GB')
    """
    s = math.ceil(s/8)
    mem = ['B', 'KB', 'MB', 'GB', 'TB', 'PB']
    for x in range(1, 6):
        if s > 1000:
            s = math.ceil(s / 1024)
            size = mem[x]
    return s, size

################################################################

# def setup() -> None:

#     # List of packages to install
#     packages = [
#         "pip",
#         "setuptools",
#         "mistune"
#     ]

#     print(f"Installing {len(packages)} package(s)...")
#     try:
#         # Use `python -m pip` so we always target the correct environment
#         cmd = [sys.executable, "-m", "pip", "install", "-U", *packages]
#         subprocess.check_call(cmd)
#         print("\nAll packages installed successfully.")
#     except subprocess.CalledProcessError as e:
#         print(f"\nError while installing packages (exit code {e.returncode})", file=sys.stderr)
#         sys.exit(e.returncode)

def deploy():

    tmp = tempfile.mkdtemp()
    tmp = pathlib.Path(tmp) / "html"

    # recursively copy everything to the tmp directory
    # make a new git repo and push everything to the branch
    # this will make github display the webpages
    shutil.copytree('html', tmp)

    os.chdir(tmp)

    print('====================')
    print(f' Redoing git in temporary folder')
    print(f" {tmp}")

    # create readme with data
    timestamp = time.strftime("%Y-%m-%d %H:%M")
    readme = f"# Blog\n\nThis site is automatically generated\n\nUpdated on {timestamp}\n\nhttps://walchko.github.io/"
    with open('readme.md', 'w') as fd:
        fd.write(readme)

    run('git init')
    run('git add *')
    run('git commit -m "updated"')

    REMOTE = "git@github.com:walchko/walchko.github.io.git"
    # REPO = "github.com/walchko/walchko.github.io"
    BRANCH = "master"
    git_push = f'git push --force {REMOTE} master:{BRANCH}'
    print('====================')
    print(f" {git_push}")
    print('====================')

    run(git_push)


def build_page(src_path):
    class CustomImageRenderer(mistune.HTMLRenderer):
        def image(self, text, url, title=None):
            safe_url = self.safe_url(url)
            safe_alt = html.escape(text)

            width_attr = ""
            center = False

            if title:
                for part in title.split():
                    if part == "center":
                        center = True
                    elif part.endswith(("px", "%")) or part.isdigit():
                        width_attr = f' width="{html.escape(part)}"'

            img_tag = f'<img src="{safe_url}" alt="{safe_alt}"{width_attr} />'

            if center:
                return f'<div style="text-align: center;">{img_tag}</div>'
            return img_tag

    mdpath = src_path
    out = pathlib.Path("html") / src_path.with_suffix(".html").name

    convert = mistune.create_markdown(renderer=CustomImageRenderer())
    md_txt = mdpath.read_text(encoding="utf-8")
    html_txt = "<html><head></head><body>" + convert(md_txt) + "</body><html>"
    out.write_text(html_txt, encoding="utf-8")

def build(src_path):
    src_path = pathlib.Path(src_path)

    # remove any nonsense in current directory
    rm(find(src_path,".DS_Store"))

    rmdir("html")
    mkdir("html")

    # build pages
    build_page(src_path / "index.md")

    shutil.copytree(src_path / "Publications", "html/Publications")
    shutil.copytree(src_path / "pics", "html/pics")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="A simple example of argparse usage",
        # epilog="Example: python script.py input.txt -o output.txt --verbose"
    )

    parser.add_argument(
        "-p", "--path",
        default="./source",
        help="source file location"
    )

    parser.add_argument(
        "-b", "--build",
        action="store_true",
    )

    parser.add_argument(
        "-d", "--deploy",
        action="store_true"
    )

    args = parser.parse_args()

    if (args.build is False) and (args.deploy is False):
        print("please select build or deploy")
        sys.exit(-1)

    if args.build:
        build(args.path)

    if args.deploy:
        deploy()
