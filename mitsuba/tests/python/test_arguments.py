# Copyright 2025-2026 João Vítor Silva
# SPDX-License-Identifier: Apache-2.0
# Modified by Pavlos Mavridis, 2026: mitsubaLutMaxError.

"""The invalidValues and mitsubaLutMaxError file format arguments, the colour space tag on colour
constants and the file's normals kept next to flat ones."""

import os
import struct
import tempfile
import unittest
import zlib

from pxr import Tf, UsdShade

import usd_scene_import_test as t


def surface_of(stage, material_path):
    material = UsdShade.Material(stage.GetPrimAtPath(material_path))
    return UsdShade.Shader(material.ComputeSurfaceSource("mtlx")[0].GetPrim())


class InvalidValuesTest(t.StageTestCase):
    def test_drop_is_the_default_and_keeps_the_rest(self):
        for args in ({}, {"invalidValues": "drop"}, {"invalidValues": "DROP"}):
            with self.subTest(args=args):
                stage = t.open_stage(t.data("unsupported.xml"), **args)
                self.assertTrue(stage.GetPrimAtPath("/Scene/Shapes/Ball"))
                self.assertFalse(stage.GetPrimAtPath("/Scene/Shapes/Fur"))
                dropped = stage.GetRootLayer().customLayerData["mitsuba"]["dropped"]
                self.assertEqual(len(dropped), 1)
                self.assertIn("hair", dropped[0])

    def test_refuse_refuses_a_file_with_a_dropped_element(self):
        for value in ("refuse", "Refuse"):
            with self.subTest(value=value):
                with self.assertRaises(Tf.ErrorException) as context:
                    t.open_stage(t.data("unsupported.xml"), invalidValues=value)
                self.assertIn("refused", str(context.exception))

    def test_refuse_opens_a_file_with_nothing_to_drop(self):
        stage = t.open_stage(t.data("minimal.xml"), invalidValues="refuse")
        self.assertEqual(stage.GetDefaultPrim().GetPath(), "/Scene")
        self.assertTrue(stage.GetPrimAtPath("/Scene/Shapes"))

    def test_an_unknown_value_is_an_error_that_does_not_echo_it(self):
        for value in ("zzmarker", "warn", "error", ""):
            with self.subTest(value=value):
                with self.assertRaises(Tf.ErrorException) as context:
                    t.open_stage(t.data("minimal.xml"), invalidValues=value)
                # USD adds its own line with the whole path; the plugin's line
                # names the argument and not the value.
                ours = [line for line in str(context.exception).splitlines()
                        if "must be drop or refuse" in line]
                self.assertEqual(len(ours), 1)
                self.assertIn("invalidValues", ours[0])
                self.assertNotIn("zzmarker", ours[0])

    def test_refuse_in_a_subprocess_names_the_argument(self):
        ok, err = t.open_in_subprocess(
            t.data("unsupported.xml") + ":SDF_FORMAT_ARGS:invalidValues=refuse")
        self.assertFalse(ok)
        self.assertIn("invalidValues=refuse", err)


class LutMaxErrorTest(t.StageTestCase):
    SCENE = """<scene version="3.0.0"><shape type="cube"><bsdf type="diffuse">
        <texture name="reflectance" type="lut">
            <texture name="input" type="bitmap"><string name="filename" value="a.png"/></texture>
            <string name="filename" value="table.png"/><boolean name="curve" value="true"/>
        </texture></bsdf></shape></scene>"""

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        # A curve with a soft step, which a formula only comes close to.
        row = bytes(round(255 / (1 + 2.718281828 ** ((128 - i) / 12))) for i in range(256))
        png = b"\x89PNG\r\n\x1a\n"
        for kind, body in ((b"IHDR", struct.pack(">IIBBBBB", 256, 1, 8, 0, 0, 0, 0)),
                           (b"IDAT", zlib.compress(b"\0" + row)), (b"IEND", b"")):
            png += struct.pack(">I", len(body)) + kind + body
            png += struct.pack(">I", zlib.crc32(kind + body))
        with open(os.path.join(folder.name, "table.png"), "wb") as f:
            f.write(png)
        self.scene = os.path.join(folder.name, "scene.xml")
        with open(self.scene, "w", encoding="utf-8") as f:
            f.write(self.SCENE)

    def reads_the_table(self, **args):
        stage = t.open_stage(self.scene, **args)
        files = [p.GetAttribute("inputs:file").Get() for p in stage.Traverse()
                 if p.HasAttribute("inputs:file")]
        self.assertIn("a.png", [f.path for f in files])
        return "table.png" in [f.path for f in files]

    def test_the_limit_chooses_between_the_formula_and_the_table(self):
        self.assertTrue(self.reads_the_table(mitsubaLutMaxError="0"))
        self.assertFalse(self.reads_the_table(mitsubaLutMaxError="1"))

    def test_a_malformed_limit_is_the_default(self):
        default = self.reads_the_table()
        for value in ("-1", "much", "nan", "inf", ""):
            with self.subTest(value=value):
                self.assertEqual(self.reads_the_table(mitsubaLutMaxError=value), default)


class ColourSpaceTest(t.StageTestCase):
    def test_colour_constants_are_tagged_linear_rec709(self):
        stage = t.open_stage(t.data("lights.xml"))
        checked = 0
        for prim in stage.Traverse():
            if prim.GetPath().HasPrefix("/Scene/Materials") and prim.IsA(UsdShade.Shader):
                for shader_input in UsdShade.Shader(prim).GetInputs():
                    attr = shader_input.GetAttr()
                    if str(attr.GetTypeName()) == "color3f" and not shader_input.HasConnectedSource():
                        self.assertEqual(attr.GetColorSpace(), "lin_rec709", attr.GetPath())
                        checked += 1
        self.assertGreaterEqual(checked, 3)  # base_color and two emission colours

    def test_the_default_base_color_is_tagged(self):
        stage = t.open_stage(t.data("minimal.xml"))
        base = surface_of(stage, "/Scene/Materials/Default").GetInput("base_color")
        self.assertEqual(base.GetAttr().GetColorSpace(), "lin_rec709")


class FileNormalsTest(t.StageTestCase):
    def setUp(self):
        self.stage = t.open_stage(t.data("file_normals.xml"))

    def test_flat_normals_keep_the_files_normals_as_data(self):
        flat = self.stage.GetPrimAtPath("/Scene/Shapes/Flat")
        self.assertTrue(flat)
        attr = flat.GetAttribute("mitsuba:fileNormals")
        self.assertTrue(attr)
        self.assertEqual(str(attr.GetTypeName()), "normal3f[]")
        self.assertEqual(attr.GetMetadata("interpolation"), "faceVarying")
        self.assertEqual(len(attr.Get()), 4)
        self.assertEqual(tuple(attr.Get()[0]), (0, 0, 1))
        # The normals in use are the flat ones, one per face.
        normals = flat.GetAttribute("normals")
        self.assertEqual(normals.GetMetadata("interpolation"), "uniform")
        self.assertEqual(len(normals.Get()), 1)

    def test_a_mesh_that_keeps_its_normals_has_no_extra_attribute(self):
        kept = self.stage.GetPrimAtPath("/Scene/Shapes/Kept")
        self.assertFalse(kept.GetAttribute("mitsuba:fileNormals"))
        self.assertEqual(len(kept.GetAttribute("normals").Get()), 4)


if __name__ == "__main__":
    t.run()
