import json
import tempfile
import unittest
from pathlib import Path

from mcap.reader import make_reader
from teleop.mcap_writer import FourCameraMcapRecorder


class EpisodeFilesTest(unittest.TestCase):
    def test_recorders_created_together_keep_both_episodes(self):
        with tempfile.TemporaryDirectory() as directory:
            first = FourCameraMcapRecorder(directory, "first", 30, camera_order=())
            second = FourCameraMcapRecorder(directory, "second", 30, camera_order=())
            paths = []
            for recorder in (first, second):
                paths.append(Path(recorder.start_episode({})))
                recorder.stop_episode()

            self.assertNotEqual(*paths)
            for path, goal in zip(paths, ("first", "second")):
                with path.open("rb") as stream:
                    reader = make_reader(stream)
                    _, _, message = next(reader.iter_messages(topics=["/episode/meta"]))
                    self.assertEqual(json.loads(message.data)["text"]["goal"], goal)
