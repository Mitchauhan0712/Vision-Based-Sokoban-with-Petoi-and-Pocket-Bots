"""No hardware required: validate export, read-only checks and flash command gates."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import pocketbot_isp as isp
from sokoban import solve

ROOT = Path(__file__).resolve().parents[1]


class ISPTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)
        self.plan = self.folder/"plan.json"
        self.plan.write_text(json.dumps(solve(json.loads((ROOT/"examples/video_board.json").read_text()))))
        self.program = self.folder/"avrdude"
        self.program.write_text("mock")
        self.vendor = self.folder/"vendor"; self.vendor.mkdir()
        self.tools = self.folder/"bin"; self.tools.mkdir()

    def fake_build(self, args):
        data = bytes((args.robot,1,2,3))
        record = bytes((len(data),0,0,0))+data
        args.out.write_text(":"+record.hex().upper()+f"{(-sum(record))%256:02X}\n:00000001FF\n")

    def export(self):
        with patch.object(isp,"build",side_effect=self.fake_build):
            return isp.export_hex(self.plan,self.vendor,self.tools)

    def test_all_robot_hex_images(self):
        output=self.export()
        manifest=isp.verify_export(self.plan)
        ids=[r["id"] for r in json.loads(self.plan.read_text())["board"]["robots"]]
        self.assertEqual([entry["robot_id"] for entry in manifest["robots"]],ids)
        self.assertEqual(len(set(entry["sha256"] for entry in manifest["robots"])),len(ids))
        self.assertTrue(all((output/f"PocketBot_{i}.hex").is_file() for i in ids))

    def test_old_hex_folder_is_not_reused(self):
        old = self.folder / "hex"
        old.mkdir()
        (old / "PocketBot_1.hex").write_text("old firmware")
        previous = self.folder / "hex_nav2"
        previous.mkdir()
        (previous / "PocketBot_1.hex").write_text("nav2 firmware")
        nav3 = self.folder / "hex_nav3"
        nav3.mkdir()
        (nav3 / "PocketBot_1.hex").write_text("nav3 firmware")
        nav4=self.folder/"hex_nav4"; nav4.mkdir()
        (nav4/"PocketBot_1.hex").write_text("nav4 firmware")
        nav5=self.folder/"hex_nav5"; nav5.mkdir()
        (nav5/"PocketBot_1.hex").write_text("nav5 firmware")
        old1800=self.folder/"hex_nav5_1800"; old1800.mkdir()
        (old1800/"PocketBot_1.hex").write_text("1800 firmware")
        old1900=self.folder/"hex_nav5_1900"; old1900.mkdir()
        (old1900/"PocketBot_1.hex").write_text("1900 firmware")
        old_final=self.folder/"hex_nav5_final"; old_final.mkdir()
        (old_final/"PocketBot_1.hex").write_text("previous final firmware")
        new = self.export()
        self.assertEqual((old_final/"PocketBot_1.hex").read_text(),"previous final firmware")
        self.assertNotEqual(old_final,new)
        self.assertEqual((old1900/"PocketBot_1.hex").read_text(),"1900 firmware")
        self.assertNotEqual(old1900,new)
        self.assertEqual((old1800/"PocketBot_1.hex").read_text(),"1800 firmware")
        self.assertNotEqual(old1800,new)
        self.assertEqual((nav5/"PocketBot_1.hex").read_text(),"nav5 firmware")
        self.assertNotEqual(nav5,new)
        self.assertEqual((nav4/"PocketBot_1.hex").read_text(),"nav4 firmware")
        self.assertEqual(new.name, "hex_nav5_boundary_A")
        self.assertEqual((nav3 / "PocketBot_1.hex").read_text(), "nav3 firmware")
        self.assertNotEqual(nav3, new)
        self.assertEqual(new.name, isp.HEX_DIR)
        self.assertNotEqual(old, new)
        self.assertEqual((old / "PocketBot_1.hex").read_text(), "old firmware")
        self.assertEqual((previous / "PocketBot_1.hex").read_text(), "nav2 firmware")
        self.assertNotEqual(previous, new)
        self.assertEqual(isp.verify_export(self.plan)["firmware_sha256"], isp.firmware_digest())
        with patch.object(isp, "firmware_digest", return_value="changed"), patch.object(isp, "_run") as run:
            with self.assertRaisesRegex(ValueError, "Firmware source changed"):
                isp.flash_robot(self.plan, 1, self.program)
            run.assert_not_called()

    def test_tamper_and_stale_plan_block(self):
        output=self.export()
        image=output/"PocketBot_1.hex"; image.write_text(":00000001FF\n")
        with self.assertRaises(ValueError): isp.verify_export(self.plan)
        with patch.object(isp,"_run") as run:
            with self.assertRaises(ValueError): isp.flash_robot(self.plan,1,self.program)
            run.assert_not_called()

    def test_reject_recovery_filename(self):
        proposal=self.folder/"petoi_relocation.json"
        proposal.write_bytes(self.plan.read_bytes())
        with self.assertRaises(ValueError): isp.export_hex(proposal,self.vendor,self.tools)

    def test_read_only_probe(self):
        def fake_run(cmd,**kwargs):
            self.assertIn("-n",cmd)
            self.assertIn("avrispmkII",cmd)
            self.assertIn("usb",cmd)
            self.assertIn("m328p",cmd)
            temp=Path(kwargs["cwd"])
            (temp/"signature.bin").write_bytes(isp.SIGNATURE)
            (temp/"lfuse.bin").write_bytes(b"\xce")
            (temp/"hfuse.bin").write_bytes(b"\xd1")
            return "ok"
        with patch.object(isp,"_run",side_effect=fake_run):
            isp.check_connection(self.program)

    def test_wrong_fuse_prevents_write(self):
        self.export()
        def fake_run(cmd,**kwargs):
            self.assertIn("-n",cmd)
            temp=Path(kwargs["cwd"])
            (temp/"signature.bin").write_bytes(isp.SIGNATURE)
            (temp/"lfuse.bin").write_bytes(b"\x62")
            (temp/"hfuse.bin").write_bytes(b"\xd1")
            return ""
        with patch.object(isp,"_run",side_effect=fake_run) as run:
            with self.assertRaises(ValueError): isp.flash_robot(self.plan,1,self.program)
            self.assertEqual(run.call_count,1)

    def test_eeprom_erase_risk_prevents_flash(self):
        self.export()
        def fake_run(cmd,**kwargs):
            temp=Path(kwargs["cwd"])
            (temp/"signature.bin").write_bytes(isp.SIGNATURE)
            (temp/"lfuse.bin").write_bytes(b"\xce")
            (temp/"hfuse.bin").write_bytes(b"\xd9")
            return "ok"
        with patch.object(isp,"_run",side_effect=fake_run) as run:
            with self.assertRaisesRegex(ValueError,"EEPROM is not protected"):
                isp.flash_robot(self.plan,1,self.program)
            self.assertEqual(run.call_count,1)
            self.assertIn("-n",run.call_args.args[0])

    def test_backup_before_flash_and_verify(self):
        self.export()
        commands=[]
        def fake_run(cmd,**kwargs):
            commands.append(cmd)
            cwd=Path(kwargs["cwd"])
            if any("signature:r:" in x for x in cmd):
                (cwd/"signature.bin").write_bytes(isp.SIGNATURE)
                (cwd/"lfuse.bin").write_bytes(b"\xce")
                (cwd/"hfuse.bin").write_bytes(b"\xd1")
            elif any("flash:r:" in x for x in cmd):
                for name in ("original_flash.hex","original_eeprom.hex"):
                    (cwd/name).write_text(":00000001FF\n")
            else:
                self.assertIn("flash:w:PocketBot_2.hex:i",cmd)
                self.assertIn("flash:v:PocketBot_2.hex:i",cmd)
                self.assertNotIn("-F",cmd)
                self.assertFalse(any("fuse:w:" in x or "lock:w:" in x for x in cmd))
            return "mock success"
        with patch.object(isp,"_run",side_effect=fake_run):
            backup=isp.flash_robot(self.plan,2,self.program)
        self.assertEqual(len(commands),3)
        self.assertTrue((backup/"upload_receipt.json").is_file())
        self.assertEqual(json.loads((backup/"upload_receipt.json").read_text())["robot_id"],2)

    def test_backup_failure_prevents_write(self):
        self.export()
        with patch.object(isp,"check_connection"),patch.object(isp,"_run",side_effect=OSError("read failed")) as run:
            with self.assertRaises(OSError): isp.flash_robot(self.plan,1,self.program)
            self.assertEqual(run.call_count,1)
            self.assertIn("-n",run.call_args.args[0])


    def test_recovery_not_a_confirmed_gui_plan(self):
        from photo_solver import PhotoSolver
        gui = PhotoSolver.__new__(PhotoSolver)
        gui.locked = False
        gui.result_dir = self.folder
        with self.assertRaises(ValueError):
            gui._confirmed_plan()

    def test_gui_second_confirmation_cancel(self):
        from photo_solver import PhotoSolver
        self.export()
        gui = PhotoSolver.__new__(PhotoSolver)
        gui.future = None; gui.hex_ready = True; gui.locked = True
        gui.result_dir=self.folder; gui.root=None; gui.uploaded_ids=set()
        gui.status=type("Status",(),{"set":lambda self,text:None})()
        def transfer(work,text,done):
            done(work())
        gui._transfer_started=transfer
        with patch("photo_solver.isp.default_programmer",return_value=self.program), \
             patch("photo_solver.simpledialog.askinteger",return_value=1), \
             patch("photo_solver.messagebox.askyesno",side_effect=[True,False]), \
             patch("photo_solver.isp.check_connection",return_value="ok") as probe, \
             patch("photo_solver.isp.flash_robot") as flash:
            gui.upload_firmware()
            probe.assert_called_once()
            flash.assert_not_called()


if __name__=="__main__":
    unittest.main()
