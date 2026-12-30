# de-oculus: list and export the interesting parts of the OVRServer RenderDoc capture.
# Run INSIDE RenderDoc: open capture-tool\ovrserver_capture.rdc, then Window > Python Shell,
# and in the shell type:
#   exec(open(r"E:\custom apps\de-oculus\scripts\24-export-capture.py").read())
# Writes capture-tool\export\ (draw list, texture list, large textures as .dds).
import os
import renderdoc as rd

OUT = r"E:\custom apps\de-oculus\capture-tool\export"
os.makedirs(OUT, exist_ok=True)
log = []

def work(c):
    sf = c.GetStructuredFile()
    names = {}
    try:
        for r in c.GetResources():
            names[r.resourceId] = r.name
    except Exception as e:
        log.append("GetResources failed: %s" % e)
    texs = c.GetTextures()
    log.append("== textures (%d)" % len(texs))
    for t in texs:
        log.append("%s | %s | %dx%d arr %d mips %d | %s" % (t.resourceId, names.get(t.resourceId, ""), t.width, t.height,
                                                       t.arraysize, t.mips, t.format.Name()))
    log.append("== actions")
    last = [0]

    def walk(acts, depth):
        for a in acts:
            outs = [str(o) for o in a.outputs if o != rd.ResourceId.Null()]
            log.append("%sEID %d %s | outputs %s | copy dst %s src %s" % ("  " * depth, a.eventId, a.GetName(sf), outs,
                                                                     a.copyDestination, a.copySource))
            last[0] = max(last[0], a.eventId)
            walk(a.children, depth + 1)
    walk(c.GetRootActions(), 0)

    # per draw: which textures does the pixel shader read? (finds the eye texture -> panel pass)
    log.append("== draws and their inputs")
    def walk2(acts):
        for a in acts:
            if a.flags & rd.ActionFlags.Drawcall:
                c.SetFrameEvent(a.eventId, False)
                st = c.GetPipelineState()
                try:
                    ro = st.GetReadOnlyResources(rd.ShaderStage.Pixel)
                    ins = []
                    for b in ro:
                        for res in (b.resources if hasattr(b, "resources") else [b.descriptor]):
                            rid = getattr(res, "resourceId", None) or getattr(res, "resource", None)
                            if rid is not None and rid != rd.ResourceId.Null():
                                ins.append(str(rid))
                    vp = st.GetViewport(0)
                    log.append("EID %d %s | reads %s | writes %s | viewport %.0f,%.0f %.0fx%.0f" % (
                        a.eventId, a.GetName(sf), ins, [str(o) for o in a.outputs if o != rd.ResourceId.Null()],
                        vp.x, vp.y, vp.width, vp.height))
                except Exception as e:
                    log.append("EID %d: pipeline query failed: %s" % (a.eventId, e))
            walk2(a.children)
    walk2(c.GetRootActions())

    # save every large texture as it is at the end of the capture
    c.SetFrameEvent(last[0], True)
    for t in texs:
        if max(t.width, t.height) < 1280:
            continue
        for sl in range(min(t.arraysize, 2)):
            s = rd.TextureSave()
            s.resourceId = t.resourceId
            s.destType = rd.FileType.DDS
            s.mip = 0
            s.slice.sliceIndex = sl
            fn = os.path.join(OUT, "tex_%s_%dx%d_s%d.dds" % (str(t.resourceId).replace("::", "_").replace(" ", ""),
                                                           t.width, t.height, sl))
            try:
                ok = c.SaveTexture(s, fn)
                log.append("saved %s -> %s" % (t.resourceId, fn))
            except Exception as e:
                log.append("save %s failed: %s" % (t.resourceId, e))

pyrenderdoc.Replay().BlockInvoke(work)
open(os.path.join(OUT, "capture-info.txt"), "w").write("\n".join(log) + "\n")
print("wrote", os.path.join(OUT, "capture-info.txt"), "-", len(log), "lines")
