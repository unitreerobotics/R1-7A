import tempfile
import unittest
from unittest.mock import patch

from mcap.reader import make_reader
from teleop.mcap_writer import FourCameraMcapRecorder


class McapCleanupTest(unittest.TestCase):
    def test_failed_finish_closes_the_file_and_allows_another_episode(self):
        with tempfile.TemporaryDirectory() as folder:
            recorder = FourCameraMcapRecorder(folder, "test", 30, camera_order=(), control_frequency=90)
            recorder.start_episode({})
            with recorder.file_handle as handle:
                with patch.object(recorder.writer, "finish", side_effect=OSError("cannot flush")):
                    with self.assertRaisesRegex(OSError, "cannot flush"):
                        recorder.stop_episode()
                self.assertTrue(handle.closed)
            recorder.stop_episode()

            path = recorder.start_episode({})
            recorder.stop_episode()
            with open(path, "rb") as stream:
                self.assertEqual(len(list(make_reader(stream).iter_messages())), 1)
