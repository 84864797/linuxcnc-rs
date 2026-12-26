//! Embedded CPython runtime used by the Rust GTK entry point to:
//! 1. register PyGObject custom widget GTypes before gtk::Builder loads the Glade file;
//! 2. dispatch GTK signal handlers to Python business callbacks.

use std::ffi::{c_char, c_void, CString};
use std::mem::transmute_copy;
use std::ptr;

const RTLD_NOW_GLOBAL: i32 = 2 | 256;

type PyRunSimpleString = unsafe extern "C" fn(*const c_char) -> i32;
type PyImportImportModule = unsafe extern "C" fn(*const c_char) -> *mut c_void;
type PyObjGetAttrString = unsafe extern "C" fn(*mut c_void, *const c_char) -> *mut c_void;
type PyObjCallFunction = unsafe extern "C" fn(*mut c_void, *const c_char, ...) -> *mut c_void;
type PyErrPrint = unsafe extern "C" fn();
type PyDecRef = unsafe extern "C" fn(*mut c_void);
type PyIsInitialized = unsafe extern "C" fn() -> i32;
type PyInitialize = unsafe extern "C" fn();

pub struct PyRuntime {
    _lib: *mut c_void,
    run: PyRunSimpleString,
    import: PyImportImportModule,
    getattr: PyObjGetAttrString,
    call_function: PyObjCallFunction,
    err_print: PyErrPrint,
    decref: PyDecRef,
}

impl PyRuntime {
    pub fn init(search_paths: &[&str]) -> Result<Self, String> {
        unsafe {
            let mut lib = ptr::null_mut();
            for name in ["libpython3.11.so.1.0", "libpython3.11.so", "libpython3.so"] {
                let c = CString::new(name).unwrap();
                lib = libc::dlopen(c.as_ptr(), RTLD_NOW_GLOBAL);
                if !lib.is_null() { break; }
            }
            if lib.is_null() { return Err("could not load libpython".to_owned()); }
            let sym = |name: &str| -> Option<*mut c_void> {
                let c = CString::new(name).unwrap();
                let p = libc::dlsym(lib, c.as_ptr());
                if p.is_null() { None } else { Some(p) }
            };
            let sym_err = |name: &str| -> Result<*mut c_void, String> {
                sym(name).ok_or_else(|| format!("missing Python symbol {}", name))
            };
            let is_init: PyIsInitialized = transmute_copy(&sym_err("Py_IsInitialized")?);
            let initialize: PyInitialize = transmute_copy(&sym_err("Py_Initialize")?);
            let run: PyRunSimpleString = transmute_copy(&sym_err("PyRun_SimpleString")?);
            let import: PyImportImportModule = transmute_copy(&sym_err("PyImport_ImportModule")?);
            let getattr: PyObjGetAttrString = transmute_copy(&sym_err("PyObject_GetAttrString")?);
            let call_function: PyObjCallFunction = transmute_copy(&sym_err("PyObject_CallFunction")?);
            let err_print: PyErrPrint = transmute_copy(&sym_err("PyErr_Print")?);
            let decref: PyDecRef = transmute_copy(&sym_err("Py_DecRef")?);

            if is_init() == 0 {
                initialize();
            }
            let mut code = String::from("import sys\n");
            for p in search_paths {
                code.push_str(&format!("sys.path.insert(0, {:?})\n", p));
            }
            // Importing gladevcp.hal_pythonplugin registers the 17 custom GTypes
            // referenced by gmoccapy.glade (EMC_Action_Open, SpeedControl, ...).
            code.push_str("import gladevcp.hal_pythonplugin\n");
            code.push_str("import gmoccapy\n");
            code.push_str("import gmoccapy_gtk_bridge\n");
            let c = CString::new(code).unwrap();
            if run(c.as_ptr()) != 0 {
                return Err("Python GType registration failed".to_owned());
            }
            Ok(PyRuntime {
                _lib: lib, run, import, getattr, call_function, err_print, decref,
            })
        }
    }

    /// Execute a Python statement in the embedded interpreter.
    pub fn run(&self, code: &str) -> Result<(), String> {
        let c = CString::new(code).map_err(|_| "invalid Python source".to_owned())?;
        if unsafe { (self.run)(c.as_ptr()) } != 0 {
            return Err("Python execution failed".to_owned());
        }
        Ok(())
    }

    /// Call `gmoccapy_gtk_bridge.dispatch(handler, widget_id, signal_name)`.
    pub unsafe fn dispatch(&self, handler: &str, widget_id: &str, signal_name: &str) {
        let module_name = CString::new("gmoccapy_gtk_bridge").unwrap();
        let module = (self.import)(module_name.as_ptr());
        if module.is_null() {
            (self.err_print)();
            return;
        }
        let func_name = CString::new("dispatch").unwrap();
        let func = (self.getattr)(module, func_name.as_ptr());
        (self.decref)(module);
        if func.is_null() {
            (self.err_print)();
            return;
        }
        let fmt = CString::new("sss").unwrap();
        let h = CString::new(handler).unwrap();
        let w = CString::new(widget_id).unwrap();
        let s = CString::new(signal_name).unwrap();
        let result = (self.call_function)(func, fmt.as_ptr(),
                                          h.as_ptr(), w.as_ptr(), s.as_ptr());
        if result.is_null() {
            (self.err_print)();
        } else {
            (self.decref)(result);
        }
        (self.decref)(func);
    }
}
