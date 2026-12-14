from check_layers import find_violations


def violations_for(backend, files):
    """Write the files into an empty backend folder and check it."""
    for relative_path, text in files.items():
        path = backend / relative_path
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
    return find_violations(backend)


def test_accepts_inward_includes(tmp_path):
    files = {
        "src/model/a.cpp": '#include "vcortex/geometry/grids.hpp"\n#include <pcl/point_types.h>\n',
        "src/main.cpp": "#include <crow.h>\n",
    }

    assert violations_for(tmp_path, files) == []


def test_reports_outward_folder_and_library(tmp_path):
    header = '#include "vcortex/model/grid.hpp"\n# include <crow.h>\n'

    assert violations_for(tmp_path, {"include/vcortex/geometry/a.hpp": header}) == [
        "include/vcortex/geometry/a.hpp:1: geometry must not use model",
        "include/vcortex/geometry/a.hpp:2: geometry must not use crow",
    ]


def test_reports_ways_around_the_table(tmp_path):
    files = {"src/model/a.cpp": '#include "../io/store.hpp"\n', "src/rules/b.cpp": ""}

    assert violations_for(tmp_path, files) == [
        "src/model/a.cpp:1: relative include hides the folder it uses",
        "src/rules/b.cpp: folder rules is not in the layer table",
    ]
