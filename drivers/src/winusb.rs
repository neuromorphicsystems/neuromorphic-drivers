use std::os::windows::ffi::OsStrExt;
use std::os::windows::io::AsRawHandle;

const KEY_CONTAINER: windows_sys::core::PCWSTR = windows_sys::w!("neuromorphic-drivers");

pub fn install() -> std::io::Result<bool> {
    let missing = missing();
    for (vendor_id, product_id, name) in &missing {
        install_package(*vendor_id, *product_id, name)?;
    }
    Ok(!missing.is_empty())
}

pub fn install_elevated(program: &std::path::Path, parameters: &str) -> std::io::Result<bool> {
    if missing().is_empty() {
        return Ok(false);
    }
    if unsafe { windows_sys::Win32::UI::Shell::IsUserAnAdmin() } != 0 {
        return install();
    }
    let program = wide(program);
    let parameters = wide(parameters);
    let mut information = windows_sys::Win32::UI::Shell::SHELLEXECUTEINFOW {
        cbSize: size_of::<windows_sys::Win32::UI::Shell::SHELLEXECUTEINFOW>() as u32,
        fMask: windows_sys::Win32::UI::Shell::SEE_MASK_NOCLOSEPROCESS
            | windows_sys::Win32::UI::Shell::SEE_MASK_NOASYNC,
        hwnd: unsafe { windows_sys::Win32::UI::WindowsAndMessaging::GetForegroundWindow() },
        lpVerb: windows_sys::w!("runas"),
        lpFile: program.as_ptr(),
        lpParameters: parameters.as_ptr(),
        nShow: windows_sys::Win32::UI::WindowsAndMessaging::SW_HIDE,
        ..Default::default()
    };
    check(unsafe { windows_sys::Win32::UI::Shell::ShellExecuteExW(&mut information) })?;
    let mut code = 0;
    unsafe {
        windows_sys::Win32::System::Threading::WaitForSingleObject(
            information.hProcess,
            windows_sys::Win32::System::Threading::INFINITE,
        );
        windows_sys::Win32::System::Threading::GetExitCodeProcess(information.hProcess, &mut code);
        windows_sys::Win32::Foundation::CloseHandle(information.hProcess);
    }
    if code == 0 {
        Ok(true)
    } else {
        Err(std::io::Error::other(format!(
            "the elevated installer exited with code {code}"
        )))
    }
}

fn missing() -> Vec<(u16, u16, String)> {
    let present = present_devices();
    let mut names = std::collections::BTreeMap::<(u16, u16), Vec<&str>>::new();
    for (vendor_id, product_id, name) in crate::devices::usb_vendor_and_product_ids() {
        names.entry((vendor_id, product_id)).or_default().push(name);
    }
    names
        .into_iter()
        .filter(|((vendor_id, product_id), _)| {
            !installed(&hardware_id(*vendor_id, *product_id), &present)
        })
        .map(|((vendor_id, product_id), names)| (vendor_id, product_id, names.join(" / ")))
        .collect()
}

fn installed(hardware_id: &str, present: &[(String, Option<String>)]) -> bool {
    let mut services = present
        .iter()
        .filter(|(device_id, _)| {
            device_id
                .to_uppercase()
                .starts_with(&format!("{hardware_id}\\"))
        })
        .map(|(_, service)| service.as_deref())
        .peekable();
    if services.peek().is_some() {
        services.all(is_winusb)
    } else {
        staged_infs(hardware_id)
            .iter()
            .any(|inf| is_winusb(inf_service(inf, hardware_id).as_deref()))
    }
}

fn present_devices() -> Vec<(String, Option<String>)> {
    let set = unsafe {
        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiGetClassDevsW(
            std::ptr::null(),
            windows_sys::w!("USB"),
            std::ptr::null_mut(),
            windows_sys::Win32::Devices::DeviceAndDriverInstallation::DIGCF_PRESENT
                | windows_sys::Win32::Devices::DeviceAndDriverInstallation::DIGCF_ALLCLASSES,
        )
    };
    if set == windows_sys::Win32::Foundation::INVALID_HANDLE_VALUE as isize {
        return Vec::new();
    }
    let mut data = windows_sys::Win32::Devices::DeviceAndDriverInstallation::SP_DEVINFO_DATA {
        cbSize: size_of::<windows_sys::Win32::Devices::DeviceAndDriverInstallation::SP_DEVINFO_DATA>(
        ) as u32,
        ..Default::default()
    };
    let devices = (0..)
        .map_while(|index| {
            check(unsafe {
                windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiEnumDeviceInfo(
                    set, index, &mut data,
                )
            })
            .ok()?;
            let mut device_id = [0u16; 256];
            let mut service = [0u16; 256];
            unsafe {
                windows_sys::Win32::Devices::DeviceAndDriverInstallation::CM_Get_Device_IDW(
                    data.DevInst,
                    device_id.as_mut_ptr(),
                    device_id.len() as u32,
                    0,
                )
            };
            Some((
                from_wide(&device_id),
                check(unsafe {
                    windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiGetDeviceRegistryPropertyW(
                        set,
                        &data,
                        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SPDRP_SERVICE,
                        std::ptr::null_mut(),
                        service.as_mut_ptr().cast(),
                        size_of_val(&service) as u32,
                        std::ptr::null_mut(),
                    )
                })
                .ok()
                .map(|()| from_wide(&service)),
            ))
        })
        .collect();
    unsafe {
        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiDestroyDeviceInfoList(set)
    };
    devices
}

fn staged_infs(hardware_id: &str) -> Vec<String> {
    let mut key = std::ptr::null_mut();
    if unsafe {
        windows_sys::Win32::System::Registry::RegOpenKeyExW(
            windows_sys::Win32::System::Registry::HKEY_LOCAL_MACHINE,
            wide(format!("SYSTEM\\DriverDatabase\\DeviceIds\\{hardware_id}")).as_ptr(),
            0,
            windows_sys::Win32::System::Registry::KEY_QUERY_VALUE,
            &mut key,
        )
    } != 0
    {
        return Vec::new();
    }
    let infs = (0..)
        .map_while(|index| {
            let mut name = [0u16; 256];
            (unsafe {
                windows_sys::Win32::System::Registry::RegEnumValueW(
                    key,
                    index,
                    name.as_mut_ptr(),
                    &mut (name.len() as u32),
                    std::ptr::null(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                )
            } == 0)
                .then(|| from_wide(&name))
        })
        .collect();
    unsafe { windows_sys::Win32::System::Registry::RegCloseKey(key) };
    infs
}

fn inf_service(inf: &str, hardware_id: &str) -> Option<String> {
    let handle = unsafe {
        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupOpenInfFileW(
            wide(inf).as_ptr(),
            std::ptr::null(),
            windows_sys::Win32::Devices::DeviceAndDriverInstallation::INF_STYLE_WIN4,
            std::ptr::null_mut(),
        )
    };
    if handle == windows_sys::Win32::Foundation::INVALID_HANDLE_VALUE {
        return None;
    }
    let service = associated_service(handle, hardware_id);
    unsafe { windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupCloseInfFile(handle) };
    service
}

fn associated_service(inf: *mut core::ffi::c_void, hardware_id: &str) -> Option<String> {
    let model = inf_lines(inf, "Manufacturer")
        .filter_map(|manufacturer| {
            let mut models = [0u16; 256];
            check(unsafe {
                windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiGetActualModelsSectionW(
                    &manufacturer,
                    std::ptr::null(),
                    models.as_mut_ptr(),
                    models.len() as u32,
                    std::ptr::null_mut(),
                    std::ptr::null(),
                )
            })
            .ok()
            .map(|()| from_wide(&models))
        })
        .flat_map(|models| inf_lines(inf, &models))
        .find(|line| {
            (2..=unsafe {
                windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupGetFieldCount(line)
            })
                .any(|index| {
                    inf_field(line, index).is_some_and(|id| id.eq_ignore_ascii_case(hardware_id))
                })
        })?;
    let mut section = [0u16; 256];
    check(unsafe {
        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupDiGetActualSectionToInstallW(
            inf,
            wide(inf_field(&model, 1)?).as_ptr(),
            section.as_mut_ptr(),
            section.len() as u32,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
        )
    })
    .ok()?;
    inf_lines(inf, &format!("{}.Services", from_wide(&section)))
        .find(|line| {
            let mut flags = 0;
            inf_field(line, 0).is_some_and(|key| key.eq_ignore_ascii_case("AddService"))
                && unsafe {
                    windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupGetIntField(
                        line, 2, &mut flags,
                    )
                } != 0
                && flags as u32
                    & windows_sys::Win32::Devices::DeviceAndDriverInstallation::SPSVCINST_ASSOCSERVICE
                    != 0
        })
        .and_then(|line| inf_field(&line, 1))
}

fn inf_lines(
    inf: *mut core::ffi::c_void,
    section: &str,
) -> impl Iterator<Item = windows_sys::Win32::Devices::DeviceAndDriverInstallation::INFCONTEXT> {
    let mut first = windows_sys::Win32::Devices::DeviceAndDriverInstallation::INFCONTEXT::default();
    let found = unsafe {
        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupFindFirstLineW(
            inf,
            wide(section).as_ptr(),
            std::ptr::null(),
            &mut first,
        )
    } != 0;
    std::iter::successors(found.then_some(first), |line| {
        let mut next =
            windows_sys::Win32::Devices::DeviceAndDriverInstallation::INFCONTEXT::default();
        (unsafe {
            windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupFindNextLine(
                line, &mut next,
            )
        } != 0)
            .then_some(next)
    })
}

fn inf_field(
    line: &windows_sys::Win32::Devices::DeviceAndDriverInstallation::INFCONTEXT,
    index: u32,
) -> Option<String> {
    let mut buffer = [0u16; 512];
    check(unsafe {
        windows_sys::Win32::Devices::DeviceAndDriverInstallation::SetupGetStringFieldW(
            line,
            index,
            buffer.as_mut_ptr(),
            buffer.len() as u32,
            std::ptr::null_mut(),
        )
    })
    .ok()
    .map(|()| from_wide(&buffer))
}

fn install_package(vendor_id: u16, product_id: u16, name: &str) -> std::io::Result<()> {
    let hardware_id = hardware_id(vendor_id, product_id);
    let stem = format!("neuromorphic_drivers_{vendor_id:04x}_{product_id:04x}");
    let directory = std::env::temp_dir().join(&stem);
    let inf_path = directory.join(format!("{stem}.inf"));
    let catalog_path = directory.join(format!("{stem}.cat"));
    let result = std::fs::create_dir_all(&directory)
        .and_then(|()| std::fs::write(&inf_path, inf(&stem, &hardware_id, name)))
        .and_then(|()| create_catalog(&catalog_path, &hardware_id, &inf_path))
        .and_then(|()| {
            sign(
                &catalog_path,
                &format!("CN={hardware_id} (neuromorphic-drivers)"),
            )
        })
        .and_then(|()| {
            check(unsafe {
                windows_sys::Win32::Devices::DeviceAndDriverInstallation::DiInstallDriverW(
                    std::ptr::null_mut(),
                    wide(&inf_path).as_ptr(),
                    windows_sys::Win32::Devices::DeviceAndDriverInstallation::DIIRFLAG_FORCE_INF,
                    &mut 0,
                )
            })
        });
    let _ = std::fs::remove_dir_all(&directory);
    result
}

fn inf(stem: &str, hardware_id: &str, name: &str) -> Vec<u8> {
    let mut today = windows_sys::Win32::Foundation::SYSTEMTIME::default();
    unsafe { windows_sys::Win32::System::SystemInformation::GetLocalTime(&mut today) };
    std::iter::once(0xFEFF)
        .chain(
            format!(
                r#"[Version]
Signature = "$Windows NT$"
Class = USBDevice
ClassGuid = {{88bae032-5a81-49f0-bc3d-a4ff138216d6}}
Provider = %Manufacturer%
CatalogFile = {stem}.cat
DriverVer = {month:02}/{day:02}/{year}, {version}.0

[Manufacturer]
%Manufacturer% = Standard, NTx86, NTamd64, NTarm64

[Standard.NTx86]
%Name% = USB_Install, {hardware_id}

[Standard.NTamd64]
%Name% = USB_Install, {hardware_id}

[Standard.NTarm64]
%Name% = USB_Install, {hardware_id}

[USB_Install]
Include = winusb.inf
Needs = WINUSB.NT

[USB_Install.Services]
Include = winusb.inf
AddService = WinUSB, 0x00000002, WinUSB_ServiceInstall

[WinUSB_ServiceInstall]
ServiceType = 1
StartType = 3
ErrorControl = 1
ServiceBinary = %12%\WinUSB.sys

[USB_Install.Wdf]
KmdfService = WINUSB, WinUSB_Install

[WinUSB_Install]
KmdfLibraryVersion = 1.11

[USB_Install.HW]
AddReg = Dev_AddReg

[Dev_AddReg]
HKR,,DeviceInterfaceGUIDs,0x10000,"{{47788174-6b90-4fcc-aab5-27418e63981b}}"

[Strings]
Manufacturer = "neuromorphic-drivers"
Name = "{name}"
"#,
                month = today.wMonth,
                day = today.wDay,
                year = today.wYear,
                version = env!("CARGO_PKG_VERSION"),
            )
            .encode_utf16(),
        )
        .flat_map(u16::to_le_bytes)
        .collect()
}

fn create_catalog(
    path: &std::path::Path,
    hardware_id: &str,
    inf: &std::path::Path,
) -> std::io::Result<()> {
    let catalog = unsafe {
        windows_sys::Win32::Security::Cryptography::Catalog::CryptCATOpen(
            wide(path).as_ptr(),
            windows_sys::Win32::Security::Cryptography::Catalog::CRYPTCAT_OPEN_CREATENEW,
            0,
            0,
            0,
        )
    };
    if catalog == windows_sys::Win32::Foundation::INVALID_HANDLE_VALUE {
        return Err(std::io::Error::last_os_error());
    }
    let result = fill_catalog(catalog, hardware_id, inf);
    unsafe { windows_sys::Win32::Security::Cryptography::Catalog::CryptCATClose(catalog) };
    result
}

fn fill_catalog(
    catalog: windows_sys::Win32::Foundation::HANDLE,
    hardware_id: &str,
    inf: &std::path::Path,
) -> std::io::Result<()> {
    put_attribute(catalog, None, "HWID1", &hardware_id.to_lowercase())?;
    put_attribute(
        catalog,
        None,
        "OS",
        "7_X86,7_X64,8_X86,8_X64,8_ARM,10_X86,10_X64,10_ARM",
    )?;
    let mut hash = [0u8; 20];
    check(unsafe {
        windows_sys::Win32::Security::Cryptography::Catalog::CryptCATAdminCalcHashFromFileHandle(
            std::fs::File::open(inf)?.as_raw_handle(),
            &mut (hash.len() as u32),
            hash.as_mut_ptr(),
            0,
        )
    })?;
    let link = windows_sys::Win32::Security::WinTrust::SPC_LINK {
        dwLinkChoice: windows_sys::Win32::Security::WinTrust::SPC_FILE_LINK_CHOICE,
        Anonymous: windows_sys::Win32::Security::WinTrust::SPC_LINK_0 {
            pwszFile: windows_sys::w!("<<<Obsolete>>>").cast_mut(),
        },
    };
    let mut encoded = [0u8; 64];
    let mut encoded_size = encoded.len() as u32;
    check(unsafe {
        windows_sys::Win32::Security::Cryptography::CryptEncodeObject(
            windows_sys::Win32::Security::Cryptography::X509_ASN_ENCODING,
            windows_sys::Win32::Security::WinTrust::SPC_CAB_DATA_OBJID,
            std::ptr::from_ref(&link).cast(),
            encoded.as_mut_ptr(),
            &mut encoded_size,
        )
    })?;
    let member = unsafe {
        windows_sys::Win32::Security::Cryptography::Catalog::CryptCATPutMemberInfo(
            catalog,
            std::ptr::null(),
            wide(
                hash.iter()
                    .map(|byte| format!("{byte:02X}"))
                    .collect::<String>(),
            )
            .as_ptr(),
            &mut windows_sys::core::GUID::from_u128(0xDE351A42_8E59_11D0_8C47_00C04FC295EE),
            0x200,
            size_of::<windows_sys::Win32::Security::Cryptography::Sip::SIP_INDIRECT_DATA>() as u32,
            std::ptr::from_ref(
                &windows_sys::Win32::Security::Cryptography::Sip::SIP_INDIRECT_DATA {
                    Data: windows_sys::Win32::Security::Cryptography::CRYPT_ATTRIBUTE_TYPE_VALUE {
                        pszObjId: windows_sys::Win32::Security::WinTrust::SPC_CAB_DATA_OBJID
                            .cast_mut(),
                        Value: blob(&encoded[..encoded_size as usize]),
                    },
                    DigestAlgorithm:
                        windows_sys::Win32::Security::Cryptography::CRYPT_ALGORITHM_IDENTIFIER {
                            pszObjId: windows_sys::Win32::Security::Cryptography::szOID_OIWSEC_sha1
                                .cast_mut(),
                            ..Default::default()
                        },
                    Digest: blob(&hash),
                },
            )
            .cast_mut()
            .cast(),
        )
    };
    if member.is_null() {
        return Err(std::io::Error::last_os_error());
    }
    put_attribute(
        catalog,
        Some(member),
        "File",
        &inf.file_name().unwrap_or_default().to_string_lossy(),
    )?;
    put_attribute(catalog, Some(member), "OSAttr", "2:5.1,2:5.2,2:6.0,2:6.1")?;
    check(unsafe {
        windows_sys::Win32::Security::Cryptography::Catalog::CryptCATPersistStore(catalog)
    })
}

fn put_attribute(
    catalog: windows_sys::Win32::Foundation::HANDLE,
    member: Option<*mut windows_sys::Win32::Security::Cryptography::Catalog::CRYPTCATMEMBER>,
    name: &str,
    value: &str,
) -> std::io::Result<()> {
    let name = wide(name);
    let mut value = wide(value);
    let flags = windows_sys::Win32::Security::Cryptography::Catalog::CRYPTCAT_ATTR_AUTHENTICATED
        | windows_sys::Win32::Security::Cryptography::Catalog::CRYPTCAT_ATTR_NAMEASCII
        | windows_sys::Win32::Security::Cryptography::Catalog::CRYPTCAT_ATTR_DATAASCII;
    let size = size_of_val(value.as_slice()) as u32;
    let attribute = unsafe {
        match member {
            Some(member) => {
                windows_sys::Win32::Security::Cryptography::Catalog::CryptCATPutAttrInfo(
                    catalog,
                    member,
                    name.as_ptr(),
                    flags,
                    size,
                    value.as_mut_ptr().cast(),
                )
            }
            None => windows_sys::Win32::Security::Cryptography::Catalog::CryptCATPutCatAttrInfo(
                catalog,
                name.as_ptr(),
                flags,
                size,
                value.as_mut_ptr().cast(),
            ),
        }
    };
    if attribute.is_null() {
        Err(std::io::Error::last_os_error())
    } else {
        Ok(())
    }
}

fn sign(path: &std::path::Path, subject: &str) -> std::io::Result<()> {
    let mut name = [0u8; 256];
    let mut size = name.len() as u32;
    check(unsafe {
        windows_sys::Win32::Security::Cryptography::CertStrToNameW(
            windows_sys::Win32::Security::Cryptography::X509_ASN_ENCODING,
            wide(subject).as_ptr(),
            windows_sys::Win32::Security::Cryptography::CERT_X500_NAME_STR,
            std::ptr::null(),
            name.as_mut_ptr(),
            &mut size,
            std::ptr::null_mut(),
        )
    })?;
    let name = &name[..size as usize];
    let result = create_certificate(name).and_then(|certificate| {
        let result = ["Root", "TrustedPublisher"]
            .into_iter()
            .try_for_each(|store| replace_certificate(store, name, certificate))
            .and_then(|()| sign_catalog(path, certificate));
        unsafe {
            windows_sys::Win32::Security::Cryptography::CertFreeCertificateContext(certificate)
        };
        result
    });
    let mut provider = 0;
    unsafe {
        windows_sys::Win32::Security::Cryptography::CryptAcquireContextW(
            &mut provider,
            KEY_CONTAINER,
            std::ptr::null(),
            windows_sys::Win32::Security::Cryptography::PROV_RSA_FULL,
            windows_sys::Win32::Security::Cryptography::CRYPT_MACHINE_KEYSET
                | windows_sys::Win32::Security::Cryptography::CRYPT_SILENT
                | windows_sys::Win32::Security::Cryptography::CRYPT_DELETEKEYSET,
        )
    };
    result
}

fn create_certificate(
    name: &[u8],
) -> std::io::Result<*mut windows_sys::Win32::Security::Cryptography::CERT_CONTEXT> {
    let mut provider = 0;
    check(unsafe {
        windows_sys::Win32::Security::Cryptography::CryptAcquireContextW(
            &mut provider,
            KEY_CONTAINER,
            std::ptr::null(),
            windows_sys::Win32::Security::Cryptography::PROV_RSA_FULL,
            windows_sys::Win32::Security::Cryptography::CRYPT_MACHINE_KEYSET
                | windows_sys::Win32::Security::Cryptography::CRYPT_SILENT,
        )
    })
    .or_else(|_| {
        check(unsafe {
            windows_sys::Win32::Security::Cryptography::CryptAcquireContextW(
                &mut provider,
                KEY_CONTAINER,
                std::ptr::null(),
                windows_sys::Win32::Security::Cryptography::PROV_RSA_FULL,
                windows_sys::Win32::Security::Cryptography::CRYPT_NEWKEYSET
                    | windows_sys::Win32::Security::Cryptography::CRYPT_MACHINE_KEYSET
                    | windows_sys::Win32::Security::Cryptography::CRYPT_SILENT,
            )
        })
    })?;
    let mut key = 0;
    let generated = check(unsafe {
        windows_sys::Win32::Security::Cryptography::CryptGenKey(
            provider,
            windows_sys::Win32::Security::Cryptography::AT_SIGNATURE,
            4096 << 16,
            &mut key,
        )
    });
    unsafe {
        if generated.is_ok() {
            windows_sys::Win32::Security::Cryptography::CryptDestroyKey(key);
        }
        windows_sys::Win32::Security::Cryptography::CryptReleaseContext(provider, 0);
    }
    generated?;
    let mut now = windows_sys::Win32::Foundation::SYSTEMTIME::default();
    unsafe { windows_sys::Win32::System::SystemInformation::GetSystemTime(&mut now) };
    let certificate = unsafe {
        windows_sys::Win32::Security::Cryptography::CertCreateSelfSignCertificate(
            0,
            &blob(name),
            0,
            &windows_sys::Win32::Security::Cryptography::CRYPT_KEY_PROV_INFO {
                pwszContainerName: KEY_CONTAINER.cast_mut(),
                dwProvType: windows_sys::Win32::Security::Cryptography::PROV_RSA_FULL,
                dwFlags: windows_sys::Win32::Security::Cryptography::CRYPT_MACHINE_KEYSET,
                dwKeySpec: windows_sys::Win32::Security::Cryptography::AT_SIGNATURE,
                ..Default::default()
            },
            &windows_sys::Win32::Security::Cryptography::CRYPT_ALGORITHM_IDENTIFIER {
                pszObjId: windows_sys::Win32::Security::Cryptography::szOID_RSA_SHA256RSA
                    .cast_mut(),
                ..Default::default()
            },
            std::ptr::null(),
            &windows_sys::Win32::Foundation::SYSTEMTIME {
                wYear: now.wYear + 10,
                wMonth: 1,
                wDay: 1,
                ..Default::default()
            },
            &windows_sys::Win32::Security::Cryptography::CERT_EXTENSIONS {
                cExtension: 1,
                rgExtension: &mut windows_sys::Win32::Security::Cryptography::CERT_EXTENSION {
                    pszObjId: windows_sys::Win32::Security::Cryptography::szOID_ENHANCED_KEY_USAGE
                        .cast_mut(),
                    fCritical: 1,
                    Value: blob(&[
                        0x30, 0x0A, 0x06, 0x08, 0x2B, 0x06, 0x01, 0x05, 0x05, 0x07, 0x03, 0x03,
                    ]),
                },
            },
        )
    };
    if certificate.is_null() {
        Err(std::io::Error::last_os_error())
    } else {
        Ok(certificate)
    }
}

fn replace_certificate(
    store_name: &str,
    name: &[u8],
    certificate: *const windows_sys::Win32::Security::Cryptography::CERT_CONTEXT,
) -> std::io::Result<()> {
    let store = unsafe {
        windows_sys::Win32::Security::Cryptography::CertOpenStore(
            windows_sys::Win32::Security::Cryptography::CERT_STORE_PROV_SYSTEM_W,
            windows_sys::Win32::Security::Cryptography::X509_ASN_ENCODING,
            0,
            windows_sys::Win32::Security::Cryptography::CERT_SYSTEM_STORE_LOCAL_MACHINE,
            wide(store_name).as_ptr().cast(),
        )
    };
    if store.is_null() {
        return Err(std::io::Error::last_os_error());
    }
    let name = blob(name);
    let result = std::iter::from_fn(|| {
        let previous = unsafe {
            windows_sys::Win32::Security::Cryptography::CertFindCertificateInStore(
                store,
                windows_sys::Win32::Security::Cryptography::X509_ASN_ENCODING,
                0,
                windows_sys::Win32::Security::Cryptography::CERT_FIND_SUBJECT_NAME,
                std::ptr::from_ref(&name).cast(),
                std::ptr::null(),
            )
        };
        (!previous.is_null()).then_some(previous)
    })
    .try_for_each(|previous| {
        check(unsafe {
            windows_sys::Win32::Security::Cryptography::CertDeleteCertificateFromStore(previous)
        })
    })
    .and_then(|()| {
        check(unsafe {
            windows_sys::Win32::Security::Cryptography::CertAddEncodedCertificateToStore(
                store,
                windows_sys::Win32::Security::Cryptography::X509_ASN_ENCODING,
                (*certificate).pbCertEncoded,
                (*certificate).cbCertEncoded,
                windows_sys::Win32::Security::Cryptography::CERT_STORE_ADD_REPLACE_EXISTING,
                std::ptr::null_mut(),
            )
        })
    });
    unsafe { windows_sys::Win32::Security::Cryptography::CertCloseStore(store, 0) };
    result
}

fn sign_catalog(
    path: &std::path::Path,
    certificate: *const windows_sys::Win32::Security::Cryptography::CERT_CONTEXT,
) -> std::io::Result<()> {
    let mut opus_information = blob(&[0x30, 0x00]);
    let mut statement_type = blob(&[
        0x30, 0x0C, 0x06, 0x0A, 0x2B, 0x06, 0x01, 0x04, 0x01, 0x82, 0x37, 0x02, 0x01, 0x15,
    ]);
    let mut attributes = [
        windows_sys::Win32::Security::Cryptography::CRYPT_ATTRIBUTE {
            pszObjId: windows_sys::Win32::Security::WinTrust::SPC_SP_OPUS_INFO_OBJID.cast_mut(),
            cValue: 1,
            rgValue: &mut opus_information,
        },
        windows_sys::Win32::Security::Cryptography::CRYPT_ATTRIBUTE {
            pszObjId: windows_sys::Win32::Security::WinTrust::SPC_STATEMENT_TYPE_OBJID.cast_mut(),
            cValue: 1,
            rgValue: &mut statement_type,
        },
    ];
    let mut context = std::ptr::null_mut();
    let result = unsafe {
        windows_sys::Win32::Security::Cryptography::SignerSignEx(
            0,
            &windows_sys::Win32::Security::Cryptography::SIGNER_SUBJECT_INFO {
                cbSize: size_of::<windows_sys::Win32::Security::Cryptography::SIGNER_SUBJECT_INFO>()
                    as u32,
                pdwIndex: &mut 0,
                dwSubjectChoice: windows_sys::Win32::Security::Cryptography::SIGNER_SUBJECT_FILE,
                Anonymous: windows_sys::Win32::Security::Cryptography::SIGNER_SUBJECT_INFO_0 {
                    pSignerFileInfo:
                        &mut windows_sys::Win32::Security::Cryptography::SIGNER_FILE_INFO {
                            cbSize: size_of::<
                                windows_sys::Win32::Security::Cryptography::SIGNER_FILE_INFO,
                            >() as u32,
                            pwszFileName: wide(path).as_ptr(),
                            hFile: std::ptr::null_mut(),
                        },
                },
            },
            &windows_sys::Win32::Security::Cryptography::SIGNER_CERT {
                cbSize: size_of::<windows_sys::Win32::Security::Cryptography::SIGNER_CERT>() as u32,
                dwCertChoice: windows_sys::Win32::Security::Cryptography::SIGNER_CERT_STORE,
                Anonymous: windows_sys::Win32::Security::Cryptography::SIGNER_CERT_0 {
                    pCertStoreInfo:
                        &mut windows_sys::Win32::Security::Cryptography::SIGNER_CERT_STORE_INFO {
                            cbSize: size_of::<
                                windows_sys::Win32::Security::Cryptography::SIGNER_CERT_STORE_INFO,
                            >() as u32,
                            pSigningCert: certificate,
                            dwCertPolicy:
                                windows_sys::Win32::Security::Cryptography::SIGNER_CERT_POLICY_CHAIN,
                            hCertStore: std::ptr::null_mut(),
                        },
                },
                hwnd: std::ptr::null_mut(),
            },
            &windows_sys::Win32::Security::Cryptography::SIGNER_SIGNATURE_INFO {
                cbSize: size_of::<windows_sys::Win32::Security::Cryptography::SIGNER_SIGNATURE_INFO>(
                ) as u32,
                algidHash: windows_sys::Win32::Security::Cryptography::CALG_SHA_256,
                dwAttrChoice: windows_sys::Win32::Security::Cryptography::SIGNER_NO_ATTR,
                Anonymous: windows_sys::Win32::Security::Cryptography::SIGNER_SIGNATURE_INFO_0 {
                    pAttrAuthcode: std::ptr::null_mut(),
                },
                psAuthenticated:
                    &mut windows_sys::Win32::Security::Cryptography::CRYPT_ATTRIBUTES {
                        cAttr: attributes.len() as u32,
                        rgAttr: attributes.as_mut_ptr(),
                    },
                psUnauthenticated: std::ptr::null_mut(),
            },
            std::ptr::null(),
            std::ptr::null(),
            std::ptr::null(),
            std::ptr::null(),
            &mut context,
        )
    };
    if result < 0 {
        return Err(std::io::Error::from_raw_os_error(result));
    }
    unsafe { windows_sys::Win32::Security::Cryptography::SignerFreeSignerContext(context) };
    Ok(())
}

fn hardware_id(vendor_id: u16, product_id: u16) -> String {
    format!("USB\\VID_{vendor_id:04X}&PID_{product_id:04X}")
}

fn is_winusb(service: Option<&str>) -> bool {
    service.is_some_and(|service| service.eq_ignore_ascii_case("WinUSB"))
}

fn check(result: windows_sys::core::BOOL) -> std::io::Result<()> {
    if result == 0 {
        Err(std::io::Error::last_os_error())
    } else {
        Ok(())
    }
}

fn blob(data: &[u8]) -> windows_sys::Win32::Security::Cryptography::CRYPT_INTEGER_BLOB {
    windows_sys::Win32::Security::Cryptography::CRYPT_INTEGER_BLOB {
        cbData: data.len() as u32,
        pbData: data.as_ptr().cast_mut(),
    }
}

fn wide(value: impl AsRef<std::ffi::OsStr>) -> Vec<u16> {
    value.as_ref().encode_wide().chain([0]).collect()
}

fn from_wide(buffer: &[u16]) -> String {
    String::from_utf16_lossy(
        &buffer[..buffer
            .iter()
            .position(|&character| character == 0)
            .unwrap_or(buffer.len())],
    )
}

#[cfg(test)]
mod tests {
    #[test]
    fn parse_inf() {
        let hardware_id = super::hardware_id(0x04B4, 0x00F5);
        let path = std::env::temp_dir().join("neuromorphic_drivers_test.inf");
        std::fs::write(
            &path,
            super::inf("neuromorphic_drivers_test", &hardware_id, "Test"),
        )
        .unwrap();
        let service = super::inf_service(&path.to_string_lossy(), &hardware_id);
        std::fs::remove_file(path).unwrap();
        assert_eq!(service.as_deref(), Some("WinUSB"));
    }
}
