#!/usr/bin/env python3
"""D1 observe -> top observation -> fine geometry -> approach/FINETUNE.

Compatibility entry: no arm enable/reset, descent, closing or lifting.
The implementation keeps the original CLI arguments and explicit no-contact
execution token, and restores the omitted MOVE_TOP_OBSERVE phase.
"""
from run_d1_top_observation import main

if __name__ == '__main__':
    main()
