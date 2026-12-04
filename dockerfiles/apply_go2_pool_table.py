import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


TABLE_GEOM = (
    '<geom name="pool_table" type="box" pos="2.16 4.025 0.40" '
    'size="0.75 1.30 0.40" rgba="0.1 0.3 0.9 1"/>'
)


def main() -> None:
    if len(sys.argv) != 2:
        raise SystemExit("Usage: apply_go2_pool_table.py PATH_TO_SCENE_XML")

    scene_path = Path(sys.argv[1])
    scene = scene_path.read_text()
    geom_pattern = re.compile(
        r'<geom\b(?=[^>]*\bname=(["\'])pool_table\1)[^>]*/>'
    )
    matches = list(geom_pattern.finditer(scene))

    if len(matches) > 1:
        raise ValueError(f"Expected at most one pool_table geom in {scene_path}")

    if matches:
        geom = matches[0].group()
        for attribute, value in (
            ("type", "box"),
            ("pos", "2.16 4.025 0.40"),
            ("size", "0.75 1.30 0.40"),
            ("rgba", "0.1 0.3 0.9 1"),
        ):
            attribute_pattern = re.compile(
                rf'(\b{attribute}\s*=\s*)(["\'])(.*?)(\2)'
            )
            if attribute_pattern.search(geom):
                geom = attribute_pattern.sub(
                    lambda match: f'{match.group(1)}"{value}"', geom, count=1
                )
            else:
                geom = geom[:-2] + f' {attribute}="{value}"/>'
        scene = scene[: matches[0].start()] + geom + scene[matches[0].end() :]
    else:
        worldbody_end = re.search(r"</worldbody\s*>", scene)
        if worldbody_end is None:
            raise ValueError(f"Could not find worldbody in {scene_path}")
        table_body = (
            '    <body name="adl_items" pos="1.0 3 0">\n'
            f"      {TABLE_GEOM}\n"
            "    </body>\n\n"
        )
        scene = (
            scene[: worldbody_end.start()]
            + table_body
            + scene[worldbody_end.start() :]
        )

    ET.fromstring(scene)
    if scene != scene_path.read_text():
        scene_path.write_text(scene)


if __name__ == "__main__":
    main()
