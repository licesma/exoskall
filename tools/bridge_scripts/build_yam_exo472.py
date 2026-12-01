"""EXO-472: build the generated I2RT YAM arm (`BuildArmGen.YAM_SPEC`: modules Y1..Y6 and the
five links link_Y12..link_Y56, no end link, no wrist cuff, no table base) into its OWN document.

Never touches `exo generated`, `arm complete`, the G1 or Luna documents or any other existing
document. The pattern is EXO-457's `width_build_exo457.py`:

  * first run: refuses if a document named DOC is open or already in the cloud folder SUBFOLDER;
    otherwise adds a NEW document, direct design, inserts `sensor module 2` LINKED (read-only),
    saves it as DOC into SUBFOLDER (made under the folder of `exo generated` if missing), builds,
    saves again;
  * later runs (after a Fusion-side fix): DOC must already be OPEN; it is activated, checked to
    be the active document, the arm is rebuilt in it (`build_arm` deletes only its own previous
    `generated_yam_arm` occurrence) and DOC is saved. No other document is saved or closed.

The axis signs and slides are the pure Python solve's (`tools/luna_solve.py --arm yam`), handed
over as a runtime `solved` on a COPY of YAM_SPEC and VERIFIED by `sweepgen.verify_solved`, the
EXO-218 Luna pattern; `BuildArmGen.YAM_SOLVED` stays None. The document is left ACTIVE so the
measurement and screenshot scripts of this issue can run against it.

Run: /usr/bin/python3 tools/fusion_run.py tools/bridge_scripts/build_yam_exo472.py --timeout 1500
"""
import importlib
import os
import sys
import time

sys.path.insert(0, '/Users/esteban/repos/exo/fusion_scripts/BuildArm')
import armgen, sweepgen, pairgen, BuildArm, BuildArmGen  # noqa: E401
importlib.reload(armgen); importlib.reload(sweepgen); importlib.reload(pairgen)
importlib.reload(BuildArm); importlib.reload(BuildArmGen)

DOC = 'yam arm exo472'
SUBFOLDER = 'exo472 yam arm'
GEN_ID = 'urn:adsk.wipprod:dm.lineage:I6f3yGrzR8S8xg8G0BP0aw'   # exo generated (folder anchor only)
SRC_ID = 'urn:adsk.wipprod:dm.lineage:CzEATRrQSnuX-w_dwKCH6A'   # sensor module 2 (inserted LINKED)
# tools/luna_solve.py --arm yam at 12037de (k = 1 of 2): Y1 +1, slides below; verified at build
SOLVED = {'signs': {'Y1': 1},
          'slides': {'Y3': -44.30000000015595, 'Y5': 20.0, 'Y6': 28.4013671875},
          'why': ('EXO-472: the answer of `tools/luna_solve.py --arm yam` (the same '
                  '`solve_axis_signs`, 2 combinations, run outside Fusion) handed over so the '
                  'Fusion UI is not held for the solve.')}
REPORT = '/tmp/exo472/build_yam.txt'

_log = log


def log(m):   # noqa: F811 - the bridge log is ASCII
    _log(str(m).encode('ascii', 'backslashreplace').decode())


def open_docs():
    return [(app.documents.item(i).name, app.documents.item(i).isModified)
            for i in range(app.documents.count)]


os.makedirs(os.path.dirname(REPORT), exist_ok=True)
prev = app.activeDocument
log('EXO-472 build YAM -> document %r' % DOC)
log('before: active %r; open %s' % (prev.name if prev else None, open_docs()))
mine = [app.documents.item(i) for i in range(app.documents.count)
        if app.documents.item(i).name == DOC]
t0 = time.time()
if mine:
    if len(mine) != 1:
        raise RuntimeError('%d open documents named %r - refusing' % (len(mine), DOC))
    doc = mine[0]
    doc.activate()
    if app.activeDocument is None or app.activeDocument.name != DOC:
        raise RuntimeError('could not activate %r' % DOC)
    des = adsk.fusion.Design.cast(app.activeProduct)
    log('REBUILD in the open document %r (v%s)' % (DOC, doc.dataFile.versionNumber
                                                  if doc.dataFile else '?'))
else:
    gen_df = app.data.findFileById(GEN_ID)
    parent = gen_df.parentFolder
    folder = None
    for i in range(parent.dataFolders.count):
        if parent.dataFolders.item(i).name == SUBFOLDER:
            folder = parent.dataFolders.item(i)
    if folder is None:
        folder = parent.dataFolders.add(SUBFOLDER)
        log('made cloud folder %r under %r' % (SUBFOLDER, parent.name))
    for i in range(folder.dataFiles.count):
        if folder.dataFiles.item(i).name == DOC:
            raise RuntimeError('%r already exists in %r but is not open - refusing (open it by '
                               'hand or pick a new name)' % (DOC, SUBFOLDER))
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    des = adsk.fusion.Design.cast(app.activeProduct)
    des.designType = adsk.fusion.DesignTypes.DirectDesignType
    src = app.data.findFileById(SRC_ID)
    occ = des.rootComponent.occurrences.addByInsert(src, adsk.core.Matrix3D.create(), True)
    log('inserted %r v%s LINKED (referenced %s)' % (src.name, src.versionNumber,
                                                    occ.isReferencedComponent))
    if not doc.saveAs(DOC, folder, 'EXO-472 YAM arm, empty + linked module', ''):
        raise RuntimeError('saveAs %r failed' % DOC)
    log('SAVED new document %r into %r' % (doc.name, folder.name))

spec = dict(BuildArmGen.YAM_SPEC, solved=SOLVED, report=REPORT)
text = BuildArmGen.build_arm(spec, app, ui, des, log)
log('BUILD RETURNED in %.1f s; head: %s' % (time.time() - t0, text.split('\n', 1)[0]))
if app.activeDocument is None or app.activeDocument.name != DOC:
    raise RuntimeError('active document changed under the build (%r) - NOT saving'
                       % (app.activeDocument.name if app.activeDocument else None))
log('save: %s' % doc.save('EXO-472 YAM arm built'))
log('document %r v%s isModified %s' % (doc.name, doc.dataFile.versionNumber, doc.isModified))
log('after: active %r; open %s' % (app.activeDocument.name if app.activeDocument else None,
                                  open_docs()))
