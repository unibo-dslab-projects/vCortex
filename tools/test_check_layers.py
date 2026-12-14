import pathlib
import tempfile
import unittest

from check_layers import find_violations


def violations_for(files):
    """Write the files into an empty backend folder and check it."""
    with tempfile.TemporaryDirectory() as temporary:
        backend = pathlib.Path(temporary)
        for relative_path, text in files.items():
            path = backend / relative_path
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        return find_violations(backend)


class FindViolationsTest(unittest.TestCase):
    def test_accepts_inward_includes(self):
        self.assertEqual(
            violations_for(
                {
                    "src/model/a.cpp": (
                        '#include "vcortex/geometry/grids.hpp"\n#include <pcl/point_types.h>\n'
                    ),
                    "src/main.cpp": "#include <crow.h>\n",
                }
            ),
            [],
        )

    def test_reports_outward_folder_and_library(self):
        self.assertEqual(
            violations_for(
                {
                    "include/vcortex/geometry/a.hpp": (
                        '#include "vcortex/model/grid.hpp"\n# include <crow.h>\n'
                    )
                }
            ),
            [
                "include/vcortex/geometry/a.hpp:1: geometry must not use model",
                "include/vcortex/geometry/a.hpp:2: geometry must not use crow",
            ],
        )

    def test_reports_ways_around_the_table(self):
        self.assertEqual(
            violations_for(
                {
                    "src/model/a.cpp": '#include "../io/store.hpp"\n',
                    "src/rules/b.cpp": "",
                }
            ),
            [
                "src/model/a.cpp:1: relative include hides the folder it uses",
                "src/rules/b.cpp: folder rules is not in the layer table",
            ],
        )


if __name__ == "__main__":
    unittest.main()
