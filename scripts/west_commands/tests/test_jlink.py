# SPDX-License-Identifier: Apache-2.0

import subprocess
from unittest.mock import patch

import pytest

from runners.jlink import JLinkBinaryRunner


@pytest.mark.parametrize("failures", [0, 1, 2, 3])
def test_flash_retries(runner_config, failures):
    runner = JLinkBinaryRunner(runner_config, "test-device")
    runner._jlink_version = (7, 88, 0)
    errors = [subprocess.CalledProcessError(i + 1, "JLinkExe") for i in range(failures)]
    with (
        patch.object(runner, "check_call", side_effect=[*errors, None]) as commander,
        patch("runners.jlink.time.sleep") as sleep,
    ):
        if failures == 3:
            with pytest.raises(subprocess.CalledProcessError) as exc:
                runner.run_flash_cmd("flash.jlink", None)
            assert exc.value is errors[-1]
        else:
            runner.run_flash_cmd("flash.jlink", None)

    assert commander.call_count == min(failures + 1, 3)
    assert sleep.call_count == min(failures, 2)
