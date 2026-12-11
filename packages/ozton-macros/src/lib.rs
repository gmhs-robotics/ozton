//! Application entrypoint for Ozton robot firmware.
use proc_macro::TokenStream;
use quote::quote;
use syn::{FnArg, ItemFn, ReturnType, parse_macro_input};

/// Initialize an Ozton runtime, recording diagnostics and build provenance
/// before devices are constructed. Return a Result containing the runtime.
#[proc_macro_attribute]
pub fn main(args: TokenStream, input: TokenStream) -> TokenStream {
    let mut function = parse_macro_input!(input as ItemFn);
    if !args.is_empty() {
        return syn::Error::new_spanned(&function.sig, "expected #[ozton::main]")
            .to_compile_error()
            .into();
    }
    let sig = &function.sig;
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
        return syn::Error::new_spanned(
            sig,
            "expected async fn main(peripherals: Peripherals) -> Result<Runtime<Robot>, E>",
        )
        .to_compile_error()
        .into();
    }
    let attrs = std::mem::take(&mut function.attrs);
    function.sig.ident = syn::Ident::new("__ozton_initialize", function.sig.ident.span());
    quote! {
        #(#attrs)*
        #[::vexide::main(banner(enabled = false))]
        async fn main(__ozton_peripherals: ::vexide::prelude::Peripherals) -> ::std::process::ExitCode {
            #function
            ::ozton::runtime::run_with_metadata(
                ::ozton::build_metadata!(),
                __ozton_initialize(__ozton_peripherals),
            ).await
        }
    }
    .into()
}
