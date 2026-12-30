//! Startup shared by raw peripherals and described hardware.
use super::*;

pub(super) fn expand_raw(mut function: ItemFn) -> TokenStream {
    let attrs = std::mem::take(&mut function.attrs);
    function.sig.ident = Ident::new("__ozton_initialize", function.sig.ident.span());
    let entrypoint = entrypoint(quote! { __ozton_initialize(__ozton_peripherals) });
    quote! {
        #(#attrs)*
        #function

        #entrypoint
    }
    .into()
}

// The upstream attribute emits absolute `::vexide` paths. Use its startup API
// through the Ozton facade so applications need only one direct dependency.
pub(super) fn entrypoint(initialize: proc_macro2::TokenStream) -> proc_macro2::TokenStream {
    quote! {
        const _: () = {
            use ::ozton::vexide::program::{CodeSignature, ProgramOptions, ProgramOwner, ProgramType};

            #[cfg_attr(target_os = "vexos", unsafe(link_section = ".code_signature"))]
            #[used]
            #[unsafe(no_mangle)]
            static __VEXIDE_CODE_SIGNATURE: CodeSignature = CodeSignature::new(
                ProgramType::User,
                ProgramOwner::Partner,
                ProgramOptions::empty(),
            );
        };

        fn main() -> ::std::process::ExitCode {
            // SAFETY: This is the only call and the first operation in main.
            unsafe { ::ozton::vexide::startup::startup() };
            let Some(__ozton_peripherals) = ::ozton::vexide::peripherals::Peripherals::take() else {
                ::std::eprintln!("Robot peripherals are already in use");
                return ::std::process::ExitCode::FAILURE;
            };
            ::ozton::vexide::runtime::block_on(::ozton::runtime::run_with_metadata(
                ::ozton::build_metadata!(),
                #initialize,
            ))
        }
    }
}

pub(super) fn validate_signature(sig: &syn::Signature) -> syn::Result<()> {
    if sig.ident != "main"
        || sig.asyncness.is_none()
        || sig.inputs.len() != 1
        || !sig.generics.params.is_empty()
        || sig.unsafety.is_some()
        || sig.constness.is_some()
        || sig.abi.is_some()
        || !matches!(sig.output, ReturnType::Type(..))
        || !matches!(sig.inputs.first(), Some(FnArg::Typed(_)))
    {
        return Err(syn::Error::new_spanned(
            sig,
            "expected `async fn main(arg: Peripherals|Hardware) -> InitResult<Runtime<Robot>>`",
        ));
    }
    Ok(())
}

pub(super) fn extract_param_type_ident(sig: &syn::Signature) -> syn::Result<Ident> {
    let Some(FnArg::Typed(pat_type)) = sig.inputs.first() else {
        return Err(syn::Error::new_spanned(sig, "expected typed parameter"));
    };
    if let Type::Path(type_path) = pat_type.ty.as_ref()
        && type_path.qself.is_none()
        && let Some(ident) = type_path.path.get_ident()
    {
        return Ok(ident.clone());
    }
    Err(syn::Error::new_spanned(
        &pat_type.ty,
        "parameter type must be a plain identifier such as `Hardware`",
    ))
}
