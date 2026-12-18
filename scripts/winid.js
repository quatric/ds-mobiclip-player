ObjC.import('CoreGraphics');
function run(argv) {
  var pid = parseInt(argv[0]);
  var l = ObjC.deepUnwrap(ObjC.castRefToObject($.CGWindowListCopyWindowInfo($.kCGWindowListOptionOnScreenOnly, 0)));
  for (var w of l) if (w.kCGWindowOwnerPID === pid && w.kCGWindowLayer === 0 && w.kCGWindowBounds.Height > 100) return w.kCGWindowNumber;
  return '';
}
