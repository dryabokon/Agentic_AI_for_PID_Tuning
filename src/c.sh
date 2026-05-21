#!/bin/bash
tmux kill-session -t split_session
tmux kill-session -t mixed_session
#tmux send-keys -t 0 "tmux kill-session -t split_session" Enter
