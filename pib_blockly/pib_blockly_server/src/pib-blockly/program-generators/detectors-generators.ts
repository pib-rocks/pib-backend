import {Block} from "blockly/core/block";
import {pythonGenerator} from "blockly/python";
import {IMPORT_LOGGING, IMPORT_VISION_PROMPT, addDefinitions} from "./util/definitions";
import {VISION_HELPER_CLASS} from "./util/function-declarations";

function ensureVisionHelper(generator: typeof pythonGenerator): string {
    addDefinitions(generator, {
        IMPORT_LOGGING,
        IMPORT_VISION_PROMPT,
    });

    return generator.provideFunction_(
        "VisionHelper",
        VISION_HELPER_CLASS(generator),
    );
}

function pyString(value: string): string {
    return JSON.stringify(value ?? "");
}

export function vision_describe_image(
    block: Block,
    generator: typeof pythonGenerator,
) {
    const language = block.getFieldValue("LANGUAGE");
    const result = generator.getVariableName(block.getFieldValue("RESULT"));
    const className = ensureVisionHelper(generator);

    return [
        `vision = ${className}()`,
        `${result} = vision.describe_image(${pyString(language)})`,
        "",
    ].join("\n");
}

