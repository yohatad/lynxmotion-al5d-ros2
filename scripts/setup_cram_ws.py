#!/usr/bin/env python3
"""Get the ROS packages CoraPlex needs, with every repository at the commit of cram_ws.repos.

This runs CoraPlex's own workspace script (.github/docker/setup_workspace.py of the CoraPlex
checkout): its apt packages, its list of repositories, the subdirectories it removes and its
patches. Four things differ: each repository is checked out at the commit given in cram_ws.repos,
not at the head of its branch; the repositories go into src/third_party/coraplex of the course
workspace, which the caller builds afterwards (CoraPlex would build it with --merge-install); ~/.bashrc is
left alone (the installer and the Docker entrypoint source the workspace); and git's global
configuration is left alone (CoraPlex adds ``safe.directory = *``, which turns off git's ownership
check for every repository).

    sudo -E OVERLAY_WS=$HOME/cram/ros_ws python3 scripts/setup_cram_ws.py $HOME/cram/cram
"""

import os
import shutil
import subprocess
import sys

import yaml

REPOS_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cram_ws.repos")


def git(path, *args):
    subprocess.run(["git", "-C", path, *args], check=True)


def has(path, obj):
    """True if the repository at path has the object (commit, or file of a commit)."""
    return subprocess.run(["git", "-C", path, "cat-file", "-e", obj], capture_output=True).returncode == 0


def main():
    if len(sys.argv) != 2:
        sys.exit(f"usage: {sys.argv[0]} CORAPLEX_CHECKOUT")
    sys.path.insert(0, os.path.join(sys.argv[1], ".github", "docker"))
    import setup_workspace as coraplex

    with open(REPOS_FILE) as file:
        pins = yaml.safe_load(file)["repositories"]

    def setup_repository(self, repo):
        pin = pins.get(repo.name)
        if pin is None or pin["url"] != repo.url:
            sys.exit(f"CoraPlex wants {repo.name} from {repo.url}, which {REPOS_FILE} does not pin")
        commit = pin["version"]
        path = os.path.join(self.workspace_src_path, repo.name)

        if not os.path.exists(path):
            print(f"Cloning {repo.name} at {commit[:7]}")
            subprocess.run(["git", "clone", "-b", repo.branch, "--single-branch", repo.url, path], check=True)
        else:
            print(f"Checking out {repo.name} at {commit[:7]}")
            # put back what an earlier run removed or patched, so the checkout cannot conflict
            for sub_path in [*repo.cleanup_dirs, *(edit.path for edit in repo.edits)]:
                if has(path, f"HEAD:{sub_path}"):
                    git(path, "checkout", "HEAD", "--", sub_path)
            if not has(path, f"{commit}^{{commit}}"):
                git(path, "fetch", "origin", repo.branch)
        git(path, "-c", "advice.detachedHead=false", "checkout", "--detach", commit)

        for sub_dir in repo.cleanup_dirs:
            if os.path.exists(os.path.join(path, sub_dir)):
                shutil.rmtree(os.path.join(path, sub_dir))
        for edit in repo.edits:
            edit.apply_to(path)

    def initialize_directories(self):
        # without "git config --global --add safe.directory *": run through sudo, git accepts the
        # repositories of the user who called sudo, and those root clones itself
        clones = os.path.join(self.src_path, "third_party", "coraplex")
        os.makedirs(clones, exist_ok=True)
        self.git_manager.workspace_src_path = clones

    coraplex.GitManager.setup_repository = setup_repository
    coraplex.WorkspaceManager.initialize_directories = initialize_directories
    coraplex.WorkspaceManager.build_workspace = lambda self: None
    coraplex.WorkspaceManager.update_bashrc = lambda self: None
    coraplex.main()


if __name__ == "__main__":
    main()
