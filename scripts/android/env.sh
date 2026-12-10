#!/usr/bin/env bash
# Source this file; does not change the user's shell configuration.
export P2_ANDROID_ROOT="${P2_ANDROID_ROOT:-$HOME/.local/share/p2-android}"
export JAVA_HOME="$P2_ANDROID_ROOT/jdk"
export ANDROID_HOME="$P2_ANDROID_ROOT/sdk"
export ANDROID_SDK_ROOT="$ANDROID_HOME"
export GRADLE_USER_HOME="$P2_ANDROID_ROOT/gradle"
export ANDROID_USER_HOME="$P2_ANDROID_ROOT/android-user"
export PATH="$JAVA_HOME/bin:$ANDROID_HOME/platform-tools:$ANDROID_HOME/cmdline-tools/17.0/bin:$PATH"
