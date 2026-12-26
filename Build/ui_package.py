"""PPUIPkgFile packer for Planet Coaster 2 Gameface UI packages."""

import os
import xml.etree.ElementTree as ET


class PPUIPkgFileInfo:
    def __init__(self, path, content):
        self.name = path
        self.content = content


class PPUIPkgFile:
    def __init__(self, basic, path):
        self.basic = basic
        self.files = []
        self.path = path

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    def write(self, name, base_path):
        rel = name.replace("\\", "/")
        with open(os.path.join(base_path, name), "rb") as f:
            content = f.read()
        self.files.append(PPUIPkgFileInfo(rel, content))

    def importall(self, base_path):
        for root_dir, _, filenames in os.walk(base_path):
            for fn in sorted(filenames):
                full = os.path.join(root_dir, fn)
                rel = os.path.relpath(full, base_path)
                self.write(rel, base_path)

    def close(self):
        root = ET.Element(
            "PPUIPKGRoot",
            {
                "file_count": str(len(self.files)),
                "icondata_count": "0",
                "game": "Planet Coaster 2",
            },
        )
        basic_path = ET.SubElement(root, "basic_path")
        basic_path.text = self.basic

        files_el = ET.SubElement(root, "files")
        for info in self.files:
            file_el = ET.SubElement(
                files_el, "ppuipkgfile", {"file_size": str(len(info.content))}
            )
            fn_el = ET.SubElement(file_el, "file_name")
            fn_el.text = info.name
            data_el = ET.SubElement(file_el, "file_content")
            data_el.text = " ".join(str(b) for b in bytearray(info.content))

        ET.SubElement(root, "types")
        with open(self.path, "wb") as f:
            f.write(ET.tostring(root))
